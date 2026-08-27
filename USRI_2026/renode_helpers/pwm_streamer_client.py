import socket
import threading
import time
import re
import struct  # Added missing import from your parse_telemetry logic
import math

# Global dictionary to keep the joint data separate and stable
joint_data_store = {
    1: {"angle": 0.0, "speed": 0.0, "accel": 0.0},
    2: {"angle": 0.0, "speed": 0.0, "accel": 0.0},
    3: {"angle": 0.0, "speed": 0.0, "accel": 0.0},
    4: {"angle": 0.0, "speed": 0.0, "accel": 0.0},
    5: {"angle": 0.0, "speed": 0.0, "accel": 0.0}
}


BOARD_CONFIGS = {
    1: {"encoder_port": 2222, "term6_port": 5555, "term5_port": 5554, "uart4_port": 4444, "gdb_port": 3333, "sim_port": 5556, "encoder_precision": 65536, "mem_EncSpeed": 0x20003308, "mem_RunTime": 0x20003498, "mem_Period10": 0x20003494},
    2: {"encoder_port": 2001, "term6_port": 2003, "term5_port": 2002, "uart4_port": 2005, "gdb_port": 3334, "sim_port": 5557, "encoder_precision": 65536, "mem_EncSpeed": 0x20002fa0, "mem_RunTime": 0x20003020, "mem_Period10": 0x2000301c},
    3: {"encoder_port": 2011, "term6_port": 2013, "term5_port": 2012, "uart4_port": 2015, "gdb_port": 3335, "sim_port": 5558, "encoder_precision": 32768, "mem_EncSpeed": 0x20002fbc, "mem_RunTime": 0x20003034, "mem_Period10": 0x20003030},
    4: {"encoder_port": 2021, "term6_port": 2023, "term5_port": 2022, "uart4_port": 2025, "gdb_port": 3336, "sim_port": 5559, "encoder_precision": 16384, "mem_EncSpeed": 0x20002fbc, "mem_RunTime": 0x20003034, "mem_Period10": 0x20003030},
    5: {"encoder_port": 2031, "term6_port": 2033, "term5_port": 2032, "uart4_port": 2035, "gdb_port": 3337, "sim_port": 6000, "encoder_precision": 16384, "mem_EncSpeed": 0x20002fbc, "mem_RunTime": 0x20003034, "mem_Period10": 0x20003030},
}
def calculate_firmware_crc(data_6bytes):
    """
    Replicates the firmware's CRC-16 loop.
    Applies polynomial 0x8005 over the modified buffer.
    """
    crc_buf = list(data_6bytes)
    
    # Mirror firmware modifications: mask byte 3, zero out bytes 4 and 5
    crc_buf[3] = crc_buf[3] & ~3
    crc_buf[4] = 0
    crc_buf[5] = 0
    
    crc_value = 0x0000
    for i in range(6):
        crc_value ^= (crc_buf[i] << 8) & 0xFFFF
        for _ in range(8):
            if crc_value & 0x8000:
                crc_value = ((crc_value << 1) ^ 0x8005) & 0xFFFF
            else:
                crc_value = (crc_value << 1) & 0xFFFF
    return crc_value

def pack_emulated_frame(position_raw, crc_value):
    """
    Packs position_raw and crc_value into a 6-byte array 
    designed to survive the destructive 8-bit shifting logic 
    in the un-modified STM32 firmware.
    """
    p0 = (position_raw >> 14) & 0x1F  
    p1 = (position_raw >> 7) & 0x7F   
    p2 = (position_raw >> 1) & 0x3F   
    
    p3_upper = (position_raw & 0x01) << 2
    c3_lower = (crc_value >> 10) & 0x03
    p3 = (p3_upper | c3_lower) & 0xFF

    c4 = (crc_value >> 3) & 0x7F
    c5 = (crc_value << 4) & 0x80

    enc_bytes = [0] * 6
    enc_bytes[0] = 0xC0 | p0  
    enc_bytes[1] = p1
    enc_bytes[2] = p2
    enc_bytes[3] = p3
    enc_bytes[4] = c4
    enc_bytes[5] = c5

    return enc_bytes

def parse_telemetry_mode_1(packet_bytes):
    if len(packet_bytes) != 72:
        return None

    joint_id = packet_bytes[3]
    if joint_id < 1 or joint_id > 5:
        return None 

    raw_angle = struct.unpack('>i', bytes(packet_bytes[4:8]))[0]
    raw_speed = struct.unpack('>i', bytes(packet_bytes[8:12]))[0]
    raw_accel = struct.unpack('>i', bytes(packet_bytes[12:16]))[0]

    joint_data_store[joint_id]["angle"] = raw_angle / 10000000.0
    joint_data_store[joint_id]["speed"] = raw_speed / 1000000.0
    joint_data_store[joint_id]["accel"] = raw_accel / 100000.0

    return joint_id

def telemetry_receive_worker(uart6_peripheral):
    """Runs in the background, consuming telemetry frames from the STM32."""
    print("[Python] Telemetry receiver thread started (listening on UART6)...")
    while True:
        try:
            raw_frame = uart6_peripheral.ReadBytes(72) 
            
            if raw_frame and len(raw_frame) == 72:
                updated_joint = parse_telemetry_mode_1(raw_frame)
                
                if updated_joint == 1:
                    print("[Telemetry J1] Smooth Angle: {:.4f} deg".format(joint_data_store[1]['angle']))
                    
        except Exception as e:
            print("[Python Telemetry Error]: %s" % e)
            time.sleep(0.1)

def start_pwm_streamer(machine_instance, joint_num):
    """
    Acts as a TCP Client connecting to Isaac Sim (Host: 5556)
    while scanning local Renode hardware peripheral registers.
    """
    config = BOARD_CONFIGS.get(joint_num)
    if not config:
        print("[Python Error] Joint %d configuration not found!" % joint_num)
        return
        
    state = {
        'client': None,          
        'j1_duty_smooth': 0.0,
        'j2_duty_smooth': 0.0,
        'filtered_deg': None,
        'joint_id': joint_num,
        'vel': 0,
        'time': 0,
        'deg': 0.0
    }

            
    
    print("[Python] Initializing Board %d" %state['joint_id'])
    def connect_to_isaac_host():
        """Background loop dedicated to establishing and maintaining connection with Isaac Sim."""
        while True:
            if state['client'] is None:
                try:
                    sim_port = config['sim_port']
                    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                    sock.connect(('127.0.0.1', sim_port))
                    state['client'] = sock
                    print("\n[Python Board %d] Linked successfully to Isaac Sim TCP Host on port %d!" %(sim_port,state['joint_id']))
                except Exception:
                    # Clear out immediately on connection drops to trigger a retry cycle
                    state['client'] = None
                    time.sleep(1.0)
            else:
                time.sleep(1.0)

    # Launch connection worker
    conn_thread = threading.Thread(target=connect_to_isaac_host)
    conn_thread.daemon = True
    conn_thread.start()

    def pwm_sampling_loop():
        print("[Python] Attempting to look up hardware modules on the Renode system bus...")
        try:
            timer1  = machine_instance["sysbus.timer1"]
            timer12 = machine_instance["sysbus.timer12"]
            timer13 = machine_instance["sysbus.timer13"]
            timer14 = machine_instance["sysbus.timer14"]
            print("[Python] Timers successfully attached by name.")
        except Exception as e:
            print("[Python CRITICAL ERROR] Failed to fetch timer: %s" % e)
            return
        
        MAX_RAW_TICKS = [2000, 2000, 3000, 1000, 1000] # absolute Max is8399.0
        DRV8874_DEADZONE = 50.0 
        ALPHA = 1#0.15
       	last_debug_time = 0
       	last_periodtimer10 = 0
        while True:
            time.sleep(0.05)  # ~60Hz matching the physics rate
            now = time.time()
            # Read hardware registers unconditionally so peripheral monitoring never freezes
            try:
                sysbus = machine_instance["sysbus"]
                cc_value = 0
                idx = state['joint_id'] - 1
                
                mem_address_vel = config.get('mem_EncSpeed')
                mem_address_runtime = config.get('mem_RunTime')
                mem_address_periodtimer10= config.get('mem_Period10')
                
                delta_periodTimer10 = int(state['time']) - int(last_periodtimer10)
                
                sysbus.WriteDoubleWord(mem_address_vel, int(state['vel']) & 0xFFFFFFFF)
                sysbus.WriteDoubleWord(mem_address_runtime, int(state['time']) & 0xFFFFFFFF)
                sysbus.WriteDoubleWord(mem_address_periodtimer10,  delta_periodTimer10 & 0xFFFFFFFF)
                
                last_periodtimer10 = state['time']
                if now - last_debug_time > 1.0:
                    RunTime_ms = sysbus.ReadDoubleWord(mem_address_runtime)
                    #print("Board %i | RunTime_ms: %i | Deg: %f" %(state['joint_id'], RunTime_ms, state['deg']))
                    last_debug_time = now
                    
                #print("Board %i | Written speed: %i | Read back speed from Renode: %i | i_DyC_Joint: %f" %(state['joint_id'], state['vel'], signed_val, i_DyC_Joint))
                # MRC1 (Joint 1): Driven by TIM13 and TIM14
                j1_fwd_ticks = float(timer13.ReadDoubleWord(0x34))
                j1_rev_ticks = float(timer14.ReadDoubleWord(0x34))
                #print("j1_fwd_ticks: %d" %j1_fwd_ticks)
                j1_fwd_filtered = j1_fwd_ticks if j1_fwd_ticks >= DRV8874_DEADZONE else 0.0
                j1_rev_filtered = j1_rev_ticks if j1_rev_ticks >= DRV8874_DEADZONE else 0.0
                
                duty_j1_fwd = float(j1_fwd_filtered) / float(MAX_RAW_TICKS[idx])
                duty_j1_rev = float(j1_rev_filtered) / float(MAX_RAW_TICKS[idx])
                duty_j1 = duty_j1_fwd - duty_j1_rev
                
                # MRC2 (Joint 2): Driven by TIM1 CH1 & CH2
                j2_fwd_ticks = float(timer1.ReadDoubleWord(0x34)) 
                j2_rev_ticks = float(timer1.ReadDoubleWord(0x38)) 
                
                j2_fwd_filtered = j2_fwd_ticks if j2_fwd_ticks >= DRV8874_DEADZONE else 0.0
                j2_rev_filtered = j2_rev_ticks if j2_rev_ticks >= DRV8874_DEADZONE else 0.0
                
                duty_j2_fwd = j2_fwd_filtered / MAX_RAW_TICKS[idx]
                duty_j2_rev = j2_rev_filtered / MAX_RAW_TICKS[idx]
                duty_j2 = duty_j2_fwd - duty_j2_rev
                
                state['j1_duty_smooth'] = (ALPHA * duty_j1) + ((1.0 - ALPHA) * state['j1_duty_smooth'])
                state['j2_duty_smooth'] = (ALPHA * duty_j2) + ((1.0 - ALPHA) * state['j2_duty_smooth'])
                
                
                duty_j = state['j1_duty_smooth'] - state['j2_duty_smooth']
                
                clamped_val = max(1000, min(2000, cc_value))
                duty_cycle = (clamped_val - 1000) / 1000.0

                payload = "PAYLOAD_%d:%.4f,%.4f,%.4f\n" % (state['joint_id'], duty_cycle, duty_j, RunTime_ms)
                #print(payload)
                #print("BOARD %d | payload: %s | j1_fwd_ticks: %d | j1_rev_ticks: %d | j2_fwd_ticks: %d | j2_rev_ticks: %d | cc_value: %d" %(state['joint_id'], payload, j1_fwd_ticks, j1_rev_ticks, j2_fwd_ticks, j2_rev_ticks, cc_value))
            except Exception as hw_error:
                print("[Python Register Read Error Board %d]: %s" %(state['joint_id'], hw_error))
                continue

            # Stream payload over if the socket connection is currently active
            if state['client'] is not None:
                try:
                    state['client'].sendall(payload.encode('utf-8'))
                    #print("Payload -> 5556: %s" % payload)
                except Exception as loop_error:
                    print("[Python Loop Error Board %d] Stream target lost or connection dropped: %s" %(state['joint_id'], repr(loop_error)))
                    try:
                        state['client'].close()
                    except:
                        pass
                    state['client'] = None

    sampling_thread = threading.Thread(target=pwm_sampling_loop)
    sampling_thread.daemon = True
    sampling_thread.start()
    
    def encoder_recieve():
        print("[Python Board %d] Setting up USART2 6-Byte Absolute Position Encoder Emulation..." % state['joint_id'])
        enc_port = config["encoder_port"]
        enc_precision = config["encoder_precision"]
        
        while True:
            try:
                # Connect to USART2 loop back engine
                u2_sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                u2_sock.connect(('127.0.0.1', enc_port)) 
                print("[ENCODER PIPE BOARD %d] Linked successfully to USART2 peripheral." % state['joint_id'])

                data_buffer = ""
                cached_joint_pos = 0.0  # Default starting position
                velocity_scale = [1e6, 1e6, 1e7, 1e7, 1e7]
                
                print("[ENCODER PIPE BOARD %d] Starting high-rate encoder stream..." % state['joint_id'])
                
                while True:
                    # 1. Non-blockingly check for new data from Isaac Sim if connected
                    client = state.get('client')
                    if client is not None:
                        try:
                            client.setblocking(False)
                            data = client.recv(1024)
                            if not data:
                                print("[ENCODER PIPE BOARD %d] Isaac host severed downstream connection." % state['joint_id'])
                                state['client'] = None
                            else:
                                data_buffer += data.decode('utf-8', errors='ignore')
                        except socket.error:
                            pass # No new network data right now, keep using cached position
                    
                    # Process any accumulated lines from Isaac Sim buffer
                    if "\n" in data_buffer:
                        lines = data_buffer.split("\n")
                        data_buffer = lines[-1]
                        for line in lines[:-1]:
                            line = line.strip()
                            if not line: continue
                            try:
                                if line.startswith("JOINT"):
                                    cached_joint_pos = float(line.split(":")[1])
                                    vel_rad = float(line.split(":")[2])
                                    vel_deg = vel_rad * (180.0 / math.pi)
                                    state['vel'] = int(vel_deg * velocity_scale[state['joint_id']-1])
                                    state['time'] = line.split(":")[3]
                            except (ValueError, IndexError) as parse_error:
                                pass

                    # 2. Continually calculate and blast encoder frames at a fast, steady rate (~200Hz)
                    normalized_deg = cached_joint_pos % 360
          	    state['deg'] = normalized_deg          
                    pos_unsigned = int((normalized_deg / 360) * enc_precision)
                    pos_unsigned = max(0, min(enc_precision-1, pos_unsigned))
                    pos = int(pos_unsigned)                    
          
                    b0 = 0xC0 
                    b1 = (pos >> 11) & 0x7F  
                    b2 = (pos >> 4) & 0x7F   
                    b3_pos = (pos & 0x0F) << 3  
                            
                    base_bytes = [b0, b1, b2, b3_pos, 0, 0] 
                    crc_value = calculate_firmware_crc(base_bytes)

                    b3 = b3_pos | ((crc_value >> 9) & 0x01) 
                    b4 = (crc_value >> 2) & 0x7F
                    b5 = (crc_value << 1) & 0x7E
                    
                    final_frame = [b0, b1, b2, b3, b4, b5]
                    
                    try:
                        u2_sock.sendall(bytes(final_frame))
                    except socket.error:
                        print("[ENCODER PIPE BOARD %d] USART2 socket dropped. Reconnecting..." % state['joint_id'])
                        break
                        
                    # High-frequency tick rate (0.005s = 200Hz) keeps the firmware clock flying
                    time.sleep(0.01)
                    
            except Exception as conn_err:
                print("[USART2 CONNECTION ERROR BOARD %d] Retrying link... %s" % (state['joint_id'], repr(conn_err)))
                time.sleep(1)

    receiver_thread = threading.Thread(target=encoder_recieve)
    receiver_thread.daemon = True
    receiver_thread.start()

