import socket
import numpy as np
import carb


# 1. Initialize Isaac Sim with the GUI window visible
from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from omni.isaac.core import World
from omni.isaac.core.articulations import ArticulationView
from isaacsim.core.utils import stage as stage_utils

# 2. Setup World and Scene
world = World(stage_units_in_meters=1.0)
# Make sure you have your robot loaded or loaded via USD path on the stage
#world.scene.add_default_ground_plane()

# Set physics dt (e.g., 100 Hz = 0.01s)
PHYSICS_DT = 0.005
world.set_simulation_dt(physics_dt=PHYSICS_DT, rendering_dt=0.033)

world.reset()

# Adjust prim path to match your robot's USD path in the GUI stage
usd_path = "/home/josh/Documents/MRC_Robot/MRC_Arm_V2.usd"
robot_prim_path = "/World/robot_description"
stage_utils.add_reference_to_stage(usd_path, robot_prim_path)

robot_view = ArticulationView(prim_paths_expr=robot_prim_path, name="robot_view")
robot_view.initialize()

# --- MULTI-PORT TCP SERVER SETUP ---
ports = [5556, 5557, 5558, 5559, 6000]
server_sockets = []
client_sockets = [None] * 5

for port in ports:
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("127.0.0.1", port))
    s.listen(1)
    s.setblocking(False)
    server_sockets.append(s)
    print(f"[Co-Sim Server] Listening on port {port}")

renode_times = [0.0] * 5
duties = [0.0] * 5
joint_indices = [0, 1, 2, 3, 4]
MRC_TORQUE_LIMIT = [20, 200, 80, 20, 15]
STALL_TORQUE = 100
BACK_EMF_DAMP = 0.1
CONTROL_DT = 0.001
ACTUATOR_TIME_CONSTANT = 0.05;
alpha = PHYSICS_DT / (ACTUATOR_TIME_CONSTANT + PHYSICS_DT)
STEPS_PER_CONTROL = int(CONTROL_DT / PHYSICS_DT)
motor_pwm = 0.0
motor_rpm = 0.0
motor_rad = 0.0
target_torque = 0.0
current_applied_torque = 0.0
applied_torques = [0.0] * 5
last_renode_time = 0.0  # Track previous timestamp to catch firmware reboots
next_control_time = world.current_time

print("[Co-Sim Server] Waiting for Renode connections to start active stepping...")

try:
    while simulation_app.is_running():
        # --- 1. ACCEPT CONNECTIONS ---
        for i in range(5):
            if client_sockets[i] is None:
                try:
                    conn, addr = server_sockets[i].accept()
                    conn.settimeout(0.02) # Fast non-blocking check timeout
                    client_sockets[i] = {"socket": conn, "buffer": ""}
                    print(f"[Co-Sim Server] Board {i+1} linked.")
                except (BlockingIOError, socket.error):
                    continue

        # --- 2. READ RENODE TELEMETRY ---
        data_received = False
        for i in range(5):
            client = client_sockets[i]
            if client is None: continue
            try:
                data = client["socket"].recv(2048)
                if not data:
                    client["socket"].close()
                    client_sockets[i] = None
                    continue
                
                client["buffer"] += data.decode('utf-8', errors='ignore')
                if "\n" in client["buffer"]:
                    lines = client["buffer"].split("\n")
                    client["buffer"] = lines[-1]
                    for line in lines[:-1]:
                        line = line.strip()
                        if "PAYLOAD" in line and ":" in line:
                            _, raw_data = line.split(":", 1)
                            parts = raw_data.split(",")
                            pwm = parts[0]
                            duty = parts[1]
                            renode_times[i] = float(parts[2])
                            duties[i] = float(duty)
                            data_received = True
                            # Motor mechanics (Board 1)
                            if i == 0:
                                motor_pwm = float(pwm) * 100.0
                                motor_rpm = 0.0 if motor_pwm <= 5.0 else float(motor_pwm * 3.0)
                                motor_rad = (motor_rpm * 2 * np.pi) / 180
                                target_torque = (motor_pwm / 100.0 * STALL_TORQUE) - (BACK_EMF_DAMP * motor_rad)
            except (socket.timeout, socket.error):
                continue

        # --- 3. PHYSICS INJECTION & MANUAL STEPPING ---
        target_renode_ms = renode_times[0]
        
        # Detect if Renode reset its time back to zero (Firmware reboot/mode change)
        if target_renode_ms < last_renode_time:
            print(f"[Co-Sim Server] Firmware reset detected! ({last_renode_time}ms -> {target_renode_ms}ms)")
            print("[Co-Sim Server] Resetting Isaac Sim world timeline to 0...")
            world.reset()
            robot_view.initialize()  # Re-initialize articulation handles after world reset
            last_renode_time = 0.0   # Reset our tracking baseline
        last_renode_time = target_renode_ms
        if data_received:
        # Compute efforts matrix
            num_robots = robot_view.count
            num_dof = robot_view.num_dof
            efforts_matrix = np.zeros((num_robots, num_dof))
        
            torques = [MRC_TORQUE_LIMIT[i] * duties[i] for i in range(len(joint_indices))]
        
            desired_torques = [MRC_TORQUE_LIMIT[i] * duties[i] for i in range(len(joint_indices))]
        
            
            for robot_idx in range(num_robots):
                for i, j_idx in enumerate(joint_indices):
                    if j_idx < num_dof and robot_idx == 0:
                        efforts_matrix[robot_idx, j_idx] = applied_torques[i]
                    
        
            for step in range(STEPS_PER_CONTROL):
                try:
                    for i in range(5):
                        applied_torques[i] += alpha * (desired_torques[i] - applied_torques[i])
        
                    print(f"Applied Torques: {[round(t, 2) for t in applied_torques]}")
                    robot_view.switch_control_mode("effort")
                    robot_view.set_joint_efforts(efforts=efforts_matrix)
                    world.step(render=(step == STEPS_PER_CONTROL - 1))
                except Exception as e:
                    carb.log_error(f"Physics Injection Failed: {e}")
        # Explicitly advance simulation and render viewport window
        #while simulation_app.is_running() and (world.current_time * 1000.0) < target_renode_ms:
            #world.step(render=False)
        
        
        
        # --- 4. FEEDBACK LOOP TO RENODE ---
        positions = robot_view.get_joint_positions()
        velocities = robot_view.get_joint_velocities()
        sim_time_ms = int(world.current_time * 1000)
        sim_time = world.current_time
        
        if sim_time >= next_control_time:
            next_control_time += CONTROL_DT
        
            if positions is not None and len(positions) > 0:
                for i in range(5):
                    client = client_sockets[i]
                    if client is not None:
                        j_idx = joint_indices[i]
                        if j_idx < len(positions[0]):
                            actual_deg = float(positions[0][j_idx]) * 180.0 / np.pi
                            response = f"JOINT{i+1}_DEG: {actual_deg:.4f} : {velocities[0][i]} : {sim_time_ms}\n"
                            if i == 0:
                                response = f"MOTOR_VEL: {motor_rpm:.4f}\n" + response
                            try:
                                print(f"Response: {response}")
                                client["socket"].sendall(response.encode('utf-8'))
                            except socket.error:
                                client["socket"].close()
                                client_sockets[i] = None

finally:
    for s in server_sockets: s.close()
    for c in client_sockets:
        if c: c["socket"].close()
    simulation_app.close()
    print("[Co-Sim Server] Application closed cleanly.")
