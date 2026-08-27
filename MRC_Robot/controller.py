import socket
import numpy as np
import carb
from omni.isaac.core.articulations import ArticulationView
from omni.kit.scripting import BehaviorScript

class robot_controller(BehaviorScript):
    def on_init(self):
        print("Running robot_controller V2.0 (Multi-Port TCP Server Mode)")
        self.robot_prim_path = str(self.prim_path)
        self.robot_view = ArticulationView(prim_paths_expr=self.robot_prim_path, name="robot _view")
        self._physics_ready = False
        self.joint_indices = [0, 1, 2, 3, 4]
        
        # --- MULTI-PORT TCP SERVER SETUP ---
        self.ports = [5556, 5557, 5558, 5559, 6000]
        self.server_sockets = []
        self.client_sockets = [None] * 5  # Index 0-4 corresponds to the 5 boards

        for port in self.ports:
            s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            s.bind(("127.0.0.1", port))
            s.listen(1)
            s.setblocking(False)
            self.server_sockets.append(s)
            print(f"[TCP Server] Listening on port {port}")

        self.duties = [0.0] * 5
        self.torques = [0.0] * 5
        self.renode_times = [0.0] * 5
        
        self.current_applied_torque = 0.0
        self.target_torque = 0.0
        self.motor_rpm = 0.0
        self.motor_rad = 0.0
        self.motor_pwm = 0.0
        self.torque_pool = 0.0

    def on_play(self):
        self.robot_view.initialize()
        self._physics_ready = True
        print(f"[JOINT DIAGNOSTIC] Names: {self.robot_view.dof_names}")

    def on_update(self, total_time: float, dt: float):
        STALL_TORQUE = 100
        MRC_TORQUE_LIMIT = [20,200,80,20,15]
        BACK_EMF_DAMP = 0.1

        if not self._physics_ready or not getattr(self.robot_view, "initialized", False):
            return

        # --- 1. ACCEPT CONNECTIONS (Non-blocking) ---
        for i in range(5):
            if self.client_sockets[i] is None:
                try:
                    conn, addr = self.server_sockets[i].accept()
                    conn.setblocking(False)
                    self.client_sockets[i] = {"socket": conn, "buffer": ""}
                    print(f"[TCP Server] Board {i+1} linked on port {self.ports[i]}")
                except (BlockingIOError, socket.error):
                    continue

        # --- 2. PROCESS INCOMING DATA ---
        for i in range(5):
            client = self.client_sockets[i]
            if client is None: continue
            
            try:
                data = client["socket"].recv(2048)
                if not data: # Disconnect
                    client["socket"].close()
                    self.client_sockets[i] = None
                    continue
                client["buffer"] += data.decode('utf-8', errors='ignore')

                if "\n" in client["buffer"]:
                    lines = client["buffer"].split("\n")
                    client["buffer"] = lines[-1]
                    for line in lines[:-1]:
                        line = line.strip()
                        if "PAYLOAD" in line and ":" in line:
                            _, raw_data = line.split(":", 1)
                            pwm, duty, runtime_ms = raw_data.split(",")
                            self.duties[i] = float(duty)
                            self.renode_times[i] = float(runtime_ms)
                            
                            # Motor mechanics (Board 1)
                            if i == 0:
                                self.motor_pwm = float(pwm) * 100.0
                                self.motor_rpm = 0.0 if self.motor_pwm <= 5.0 else float(self.motor_pwm * 3.0)
                                self.motor_rad = (self.motor_rpm * 2 * np.pi) / 180
                                all_vel = self.robot_view.get_joint_velocities(joint_indices=[0])
                                if all_vel is not None and len(all_vel) > 0:
                                    self.target_torque = (self.motor_pwm / 100.0 * STALL_TORQUE) - (BACK_EMF_DAMP * self.motor_rad)
            except (BlockingIOError, socket.error):
                continue
        
        
        # --- 3. PHYSICS INJECTION ---
        TORQUE_STEP_LIMIT = 5 
        self.current_applied_torque += np.clip(self.target_torque - self.current_applied_torque, -TORQUE_STEP_LIMIT, TORQUE_STEP_LIMIT)
        for i in range(len(self.joint_indices)):
            self.torques[i] = MRC_TORQUE_LIMIT[i] * self.duties[i]
                
        print(f"self.torques: {self.torques}")
        
        
        num_robots = self.robot_view.count
        num_dof_per_robot = self.robot_view.num_dof
        efforts_matrix = np.zeros((num_robots, num_dof_per_robot))
        
        for i in range(len(self.joint_indices)):
            self.torques[i] = MRC_TORQUE_LIMIT[i] * self.duties[i]
        
        for robot_idx in range(num_robots):
            for i, j_idx in enumerate(self.joint_indices):
                if j_idx < num_dof_per_robot:
                    if robot_idx == 0:
                        efforts_matrix[robot_idx, j_idx] = self.torques[i]
                    else:
                        efforts_matrix[robot_idx, j_idx] = 0.0
        
        
        try:
            self.robot_view.switch_control_mode("effort")
            self.robot_view.set_joint_efforts(efforts=efforts_matrix)

        except Exception as e:
            carb.log_error(f"Physics Injection Failed: {e}")

        # --- 4. FEEDBACK LOOP ---
        
        positions = self.robot_view.get_joint_positions()
        velocities = self.robot_view.get_joint_velocities()
        sim_time_ms = int(total_time * 1000)

        if positions is not None and len(positions) > 0:
            for i in range(5):
                client = self.client_sockets[i]
                if client is not None:
                    j_idx = self.joint_indices[i]
                    
                    if j_idx < len(positions[0]):
                        actual_rad =  float(positions[0][j_idx])
                        actual_deg = ((actual_rad * 180.0 / np.pi))
                    
                        response = f"JOINT{i+1}_DEG: {actual_deg:.8f} : {velocities[0][i]} : {sim_time_ms} \n"
                        if i == 0:
                            response = f"MOTOR_VEL: {self.motor_rpm:.4f}\n" + response
                        try:
                            print(f"RESPONSE: {response}")
                            client["socket"].sendall(response.encode('utf-8'))
                        except socket.error:
                            client["socket"].close()
                            self.client_sockets[i] = None

    def on_destroy(self):
        for s in self.server_sockets: s.close()
        for c in self.client_sockets:
            if c: c["socket"].close()
        print("[TCP Server] All sockets closed.")
