def start_pwm_streamer(machine_instance, joint_num):
    config = BOARD_CONFIGS.get(joint_num)
    if not config:
        print("[Python Error] Joint %d configuration not found!" % joint_num)
        return
        
    # ============================================================
    # CONFIGURATION
    # ============================================================
    UPDATE_PERIOD = 0.01       # 100 Hz
    RECONNECT_PERIOD = 1.0
    DEBUG_PERIOD = 1.0

    MAX_RAW_TICKS = [8399, 2000, 3000, 8399, 8399]
    DRV8874_DEADZONE = 50.0
    ALPHA = 1.0

    # ============================================================
    # PER-BOARD STATE
    # ============================================================
    state = {
        'joint_id': joint_num,
        'client': None, # Isaac Sim TCP socket
        'enc_sock': None, # Renode encoder TCP socket
        'data_buffer': '', # Isaac receive buffer
        # Joint state
        'deg': 0.0,
        'vel': 0,
        'time': 0,
        # PWM smoothing
        'j1_duty_smooth': 0.0,
        'j2_duty_smooth': 0.0,
        # Connection timing
        'last_isaac_attempt': 0.0,
        'last_encoder_attempt': 0.0,
        'last_debug_time': 0.0 # Debug timing
    }

    velocity_scale = [1000000, 1000000, 10000000, 10000000, 10000000]

    print(
        "[Python] Initializing Board %d"
        % state['joint_id']
    )

    # ============================================================
    # GET RENODE PERIPHERALS ONCE
    # ============================================================
    try:
        sysbus = machine_instance["sysbus"]
        timer1 = machine_instance["sysbus.timer1"]
        timer12 = machine_instance["sysbus.timer12"]
        timer13 = machine_instance["sysbus.timer13"]
        timer14 = machine_instance["sysbus.timer14"]
        print("[Python Board %d] Renode peripherals attached." % state['joint_id'])

    except Exception as e:
        print("[Python CRITICAL ERROR Board %d] Failed to fetch Renode peripherals: %s" %(state['joint_id'], e))
        return
        
    # ============================================================
    # CONNECT TO ISAAC
    # ============================================================
    def try_connect_isaac():
        if state['client'] is not None:
            return
            
        now = time.time()
        if (now - state['last_isaac_attempt'] < RECONNECT_PERIOD):
            return
            
        state['last_isaac_attempt'] = now
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.setblocking(False)
            result = sock.connect_ex(('127.0.0.1', config['sim_port']))
            # 0 = connected
            # Other values may mean connection is still pending.
            if result == 0:
                state['client'] = sock
                print("[Board %d] Connected to Isaac on port %d" % (state['joint_id'], config['sim_port']))
            else:
                # Keep it simple: close and retry next cycle
                sock.close()
        except Exception:
            state['client'] = None

    # ============================================================
    # CONNECT TO RENODE ENCODER PORT
    # ============================================================
    def try_connect_encoder():
        if state['enc_sock'] is not None:
            return
            
        now = time.time()
        if (now - state['last_encoder_attempt'] < RECONNECT_PERIOD):
            return

        state['last_encoder_attempt'] = now
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(0.1)
            sock.connect(('127.0.0.1', config['encoder_port']))
            sock.setblocking(False)
            state['enc_sock'] = sock
            print("[Board %d] Connected to encoder port %d" % (state['joint_id'],config['encoder_port']))
            
        except Exception:
            state['enc_sock'] = None
            
    # ============================================================
    # RECEIVE ISAAC DATA
    # ============================================================
    def receive_isaac_data():
        client = state['client']
        if client is None:
            return
            
        while True:
            try:
                data = client.recv(4096)
                if not data:
                    print("[Board %d] Isaac disconnected." % state['joint_id'])
                    try:
                        client.close()
                    except:
                        pass
                        
                    state['client'] = None
                    return

                state['data_buffer'] += data.decode('utf-8', errors='ignore')

            except BlockingIOError:
                # No more data available right now
                break

            except socket.error:
                break

            except Exception as e:
                print("[Board %d] Isaac receive error: %s"% (state['joint_id'], e))
                break

        # --------------------------------------------------------
        # Process complete lines
        # --------------------------------------------------------
        if "\n" not in state['data_buffer']:
            return
            
        lines = state['data_buffer'].split("\n")

        # Keep incomplete final line
        state['data_buffer'] = lines[-1]

        for line in lines[:-1]:
            line = line.strip()
            if not line:
                continue

            if not line.startswith("JOINT"):
                continue

            try:
                parts = line.split(":")
                if len(parts) < 4:
                    continue

                cached_joint_pos = float(parts[1])
                vel_rad = float(parts[2])

                # ------------------------------------------------
                # Convert velocity
                # ------------------------------------------------
                vel_deg = (vel_rad * (180.0 / math.pi))
                state['vel'] = int(vel_deg * velocity_scale[state['joint_id'] - 1])
                state['time'] = parts[3]

                # ------------------------------------------------
                # Normalize position
                # ------------------------------------------------
                normalized_deg = (cached_joint_pos % 360.0)
                if normalized_deg < 0:
                    normalized_deg += 360.0

                state['deg'] = normalized_deg

            except (ValueError, IndexError):
                pass


    # ============================================================
    # WRITE VELOCITY INTO FIRMWARE
    # ============================================================
    def update_firmware_velocity():
        try:
            mem_address = config['mem_EncSpeed']
            sysbus.WriteDoubleWord(mem_address, int(state['vel']) & 0xFFFFFFFF)

        except Exception as e:
            print("[Board %d] Velocity write error: %s" % (state['joint_id'], e))

    # ============================================================
    # READ PWM AND RUNTIME
    # ============================================================
    def read_pwm_and_runtime():
        idx = state['joint_id'] - 1
        try:
            # ----------------------------------------------------
            # Firmware runtime
            # ----------------------------------------------------
            mem_runtime = config['mem_RunTime']
            runtime_ms = sysbus.ReadDoubleWord(mem_runtime)

            # ----------------------------------------------------
            # MRC1
            # ----------------------------------------------------
            j1_fwd_ticks = float(timer13.ReadDoubleWord(0x34))
            j1_rev_ticks = float(timer14.ReadDoubleWord(0x34))

            j1_fwd_filtered = (j1_fwd_ticks if j1_fwd_ticks >= DRV8874_DEADZONE else 0.0)
            j1_rev_filtered = (j1_rev_ticks if j1_rev_ticks >= DRV8874_DEADZONE else 0.0)

            duty_j1_fwd = (j1_fwd_filtered / float(MAX_RAW_TICKS[idx]))
            duty_j1_rev = (j1_rev_filtered / float(MAX_RAW_TICKS[idx]))
            duty_j1 = (duty_j1_fwd - duty_j1_rev)

            # ----------------------------------------------------
            # MRC2
            # ----------------------------------------------------
            j2_fwd_ticks = float(timer1.ReadDoubleWord(0x34))
            j2_rev_ticks = float(timer1.ReadDoubleWord(0x38))

            j2_fwd_filtered = (j2_fwd_ticks if j2_fwd_ticks >= DRV8874_DEADZONE else 0.0)
            j2_rev_filtered = (j2_rev_ticks if j2_rev_ticks >= DRV8874_DEADZONE else 0.0)

            duty_j2_fwd = (j2_fwd_filtered / float(MAX_RAW_TICKS[idx]))
            duty_j2_rev = (j2_rev_filtered / float(MAX_RAW_TICKS[idx]))
            duty_j2 = (duty_j2_fwd - duty_j2_rev)

            # ----------------------------------------------------
            # Smooth PWM
            # ----------------------------------------------------
            state['j1_duty_smooth'] = (ALPHA * duty_j1 + (1.0 - ALPHA) * state['j1_duty_smooth'])
            state['j2_duty_smooth'] = (ALPHA * duty_j2 + (1.0 - ALPHA) * state['j2_duty_smooth'])
            duty_j = (state['j1_duty_smooth'] - state['j2_duty_smooth'])
            return (duty_j, runtime_ms)

        except Exception as e:
            print("[Board %d] Renode read error: %s" % (state['joint_id'], e))
            return (0.0, 0)

    # ============================================================
    # SEND PWM TO ISAAC
    # ============================================================
    def send_pwm_to_isaac(duty_j, runtime_ms):
        client = state['client']
        if client is None:
            return
            
        try:
            duty_cycle = 0.0
            payload = ("PAYLOAD_%d:%.4f,%.4f,%.4f\n" % (state['joint_id'], duty_cycle, duty_j, runtime_ms))
            client.sendall(payload.encode('utf-8'))

        except (BlockingIOError):
            # Socket temporarily full.
            # Skip this update rather than blocking.
            pass

        except Exception as e:
            print("[Board %d] Isaac send error: %s" % (state['joint_id'], e))

            try:
                client.close()
            except:
                pass
                
            state['client'] = None

    # ============================================================
    # SEND ENCODER FRAME TO RENODE
    # ============================================================
    def send_encoder_frame():
        sock = state['enc_sock']
        if sock is None:
            return

        try:
            normalized_deg = state['deg']
            pos_unsigned = int((normalized_deg / 360.0) * config['encoder_precision'])
            pos_unsigned = max(0, min(config['encoder_precision'] - 1, pos_unsigned))
            pos = int(pos_unsigned)

            # ----------------------------------------------------
            # Build encoder packet
            # ----------------------------------------------------
            b0 = 0xC0
            b1 = (pos >> 11) & 0x7F
            b2 = (pos >> 4) & 0x7F
            b3_pos = (pos & 0x0F) << 3
            base_bytes = [b0, b1, b2, b3_pos, 0, 0]
            crc_value = calculate_firmware_crc(base_bytes)

            b3 = (b3_pos |(crc_value >> 9) & 0x01)
            b4 = (crc_value >> 2) & 0x7F
            b5 = (crc_value << 1) & 0x7E
            
            final_frame = bytes([b0, b1, b2, b3, b4, b5])

            sock.sendall(final_frame)

        except (BlockingIOError):
            pass

        except Exception as e:
            print("[Board %d] Encoder send error: %s" % (state['joint_id'], e))
            try:
                sock.close()
            except:
                pass

            state['enc_sock'] = None

    # ============================================================
    # SINGLE CONTROLLED UPDATE LOOP
    # ============================================================
    def simulation_loop():
        print("[Board %d] Starting controlled simulation loop" % state['joint_id'])

        while True:
            loop_start = time.time()

            # ----------------------------------------------------
            # 1. Maintain connections
            # ----------------------------------------------------
            try_connect_isaac()
            try_connect_encoder()

            # ----------------------------------------------------
            # 2. Receive latest Isaac state
            # ----------------------------------------------------\
            receive_isaac_data()

            # ----------------------------------------------------
            # 3. Inject velocity into firmware
            # ----------------------------------------------------
            update_firmware_velocity()

            # ----------------------------------------------------
            # 4. Read Renode firmware state and PWM
            # ----------------------------------------------------
            duty_j, runtime_ms = (read_pwm_and_runtime())

            # ----------------------------------------------------
            # 5. Send PWM back to Isaac
            # ----------------------------------------------------
            send_pwm_to_isaac(duty_j, runtime_ms)

            # ----------------------------------------------------
            # 6. Send encoder position to Renode
            # ----------------------------------------------------
            send_encoder_frame()

            # ----------------------------------------------------
            # 7. Debug once per second
            # ----------------------------------------------------
            now = time.time()

            if (now - state['last_debug_time'] >= DEBUG_PERIOD):
                print("Board %d | RunTime_ms: %d | Angle: %.3f | Vel: %d | PWM: %.4f" % (state['joint_id'], runtime_ms, state['deg'], state['vel'], duty_j))
                state['last_debug_time'] = now

            # ----------------------------------------------------
            # 8. Maintain controlled loop frequency
            # ----------------------------------------------------
            elapsed = (time.time() - loop_start)
            sleep_time = (UPDATE_PERIOD - elapsed)
            if sleep_time > 0:
                time.sleep(sleep_time)

    # ============================================================
    # START ONE THREAD FOR THIS BOARD
    # ============================================================
    board_thread = threading.Thread(target=simulation_loop)
    board_thread.daemon = True
    board_thread.start()
