import socket
import numpy as np
import carb

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": False})

from omni.isaac.core import World
from omni.isaac.core.articulations import ArticulationView
from isaacsim.core.utils import stage as stage_utils


# ============================================================
# SIMULATION SETUP
# ============================================================

PHYSICS_DT = 0.016       # 1 ms / 1 kHz physics
CONTROL_DT = 0.005       # 5 ms / 200 Hz controller
STEPS_PER_CONTROL = round(CONTROL_DT / PHYSICS_DT)

ACTUATOR_TIME_CONSTANT = 0.010
ACTUATOR_ALPHA = PHYSICS_DT / (ACTUATOR_TIME_CONSTANT + PHYSICS_DT)

world = World(stage_units_in_meters=1.0)
world.set_simulation_dt(
    physics_dt=PHYSICS_DT,
    rendering_dt=0.033
)
world.reset()


# ============================================================
# ROBOT SETUP
# ============================================================

usd_path = "/home/josh/Documents/MRC_Robot/MRC_Arm_V2.usd"
robot_prim_path = "/World/robot_description"

stage_utils.add_reference_to_stage(
    usd_path,
    robot_prim_path
)

robot_view = ArticulationView(
    prim_paths_expr=robot_prim_path,
    name="robot_view"
)
robot_view.initialize()


# ============================================================
# TCP SETUP
# ============================================================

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
    print(f"[Co-Sim] Listening on port {port}")


# ============================================================
# ROBOT / CONTROL STATE
# ============================================================

joint_indices = [0, 1, 2, 3, 4]

MRC_TORQUE_LIMIT = [
    20.0,
    200.0,
    80.0,
    20.0,
    15.0
]

# Latest command received from Renode
duties = [0.0] * 5
renode_times = [0.0] * 5

# Torque actually applied to Isaac
applied_torques = [0.0] * 5

# Tracks whether a new command was received this loop
data_received = False

# Motor diagnostic values
motor_pwm = 0.0
motor_rpm = 0.0

print("[Co-Sim] Waiting for Renode connections...")


# ============================================================
# MAIN LOOP
# ============================================================

try:
    while simulation_app.is_running():

        # ----------------------------------------------------
        # 1. ACCEPT RENODE CONNECTIONS
        # ----------------------------------------------------

        for i in range(5):
            if client_sockets[i] is not None:
                continue

            try:
                conn, addr = server_sockets[i].accept()
                conn.settimeout(0.002)

                client_sockets[i] = {
                    "socket": conn,
                    "buffer": ""
                }

                print(f"[Co-Sim] Board {i + 1} connected.")

            except (BlockingIOError, socket.error):
                continue


        # ----------------------------------------------------
        # 2. READ RENODE COMMANDS
        # ----------------------------------------------------

        data_received = False

        for i in range(5):

            client = client_sockets[i]

            if client is None:
                continue

            try:
                data = client["socket"].recv(2048)

                if not data:
                    client["socket"].close()
                    client_sockets[i] = None
                    continue

                client["buffer"] += data.decode(
                    "utf-8",
                    errors="ignore"
                )

                if "\n" not in client["buffer"]:
                    continue

                lines = client["buffer"].split("\n")
                client["buffer"] = lines[-1]

                for line in lines[:-1]:

                    line = line.strip()

                    if "PAYLOAD" not in line or ":" not in line:
                        continue

                    try:
                        _, raw_data = line.split(":", 1)
                        parts = raw_data.split(",")

                        if len(parts) < 3:
                            continue

                        pwm = float(parts[0])
                        duty = float(parts[1])
                        renode_time = float(parts[2])

                        # Duty is expected to be -1.0 to +1.0
                        duty = max(-1.0, min(1.0, duty))

                        duties[i] = duty
                        renode_times[i] = renode_time
                        data_received = True

                        # ------------------------------------
                        # Board 1 motor diagnostic model
                        # ------------------------------------

                        if i == 0:
                            motor_pwm = pwm * 100.0

                            if motor_pwm <= 5.0:
                                motor_rpm = 0.0
                            else:
                                motor_rpm = motor_pwm * 3.0

                    except (ValueError, IndexError) as e:
                        print(
                            f"[Co-Sim] Bad PAYLOAD Board {i + 1}: "
                            f"{line} ({e})"
                        )

            except socket.timeout:
                continue

            except socket.error:
                client["socket"].close()
                client_sockets[i] = None


        # ----------------------------------------------------
        # 3. ONLY ADVANCE ISAAC WHEN RENODE HAS NEW DATA
        # ----------------------------------------------------

        if not data_received:
            simulation_app.update()
            continue


        # ----------------------------------------------------
        # 4. CALCULATE DESIRED TORQUES
        # ----------------------------------------------------

        desired_torques = [
            MRC_TORQUE_LIMIT[i] * duties[i]
            for i in range(5)
        ]

        print(
            "[Co-Sim] Desired torque: "
            + ", ".join(
                f"{t:.2f}"
                for t in desired_torques
            )
        )


        # ----------------------------------------------------
        # 5. ADVANCE ISAAC BY EXACTLY ONE CONTROL PERIOD
        #
        #    5 x 1 ms physics steps = 5 ms controller period
        #
        #    Actuator dynamics are updated every 1 ms.
        # ----------------------------------------------------

        fstep_start = world.current_time

        for step in range(STEPS_PER_CONTROL):
            before = world.current_time

            robot_view.switch_control_mode("effort")
            robot_view.set_joint_efforts(efforts=efforts_matrix)
            world.step(render=False)

            after = world.current_time
 
            print(
                f"[PHYSICS] step={step} "
                f"{before * 1000:.3f} -> "
                f"{after * 1000:.3f} ms "
                f"delta={(after - before) * 1000:.3f} ms"
            )

        step_end = world.current_time

        print(
            f"[CONTROL] "
            f"{step_start * 1000:.3f} -> "
            f"{step_end * 1000:.3f} ms "
            f"delta={(step_end - step_start) * 1000:.3f} ms"
        )

        # ----------------------------------------------------
        # 6. UPDATE ISAAC GUI
        # ----------------------------------------------------

        simulation_app.update()


        # ----------------------------------------------------
        # 7. READ SIMULATION STATE
        # ----------------------------------------------------

        positions = robot_view.get_joint_positions()
        velocities = robot_view.get_joint_velocities()

        if positions is None or len(positions) == 0:
            continue

        sim_time_ms = int(
            world.current_time * 1000.0
        )


        # ----------------------------------------------------
        # 8. SEND SENSOR FEEDBACK TO RENODE
        # ----------------------------------------------------

        for i in range(5):

            client = client_sockets[i]

            if client is None:
                continue

            joint_idx = joint_indices[i]

            if joint_idx >= len(positions[0]):
                continue

            actual_deg = (
                float(positions[0][joint_idx])
                * 180.0
                / np.pi
            )

            actual_vel = float(
                velocities[0][joint_idx]
            )

            response = (
                f"JOINT{i + 1}_DEG: "
                f"{actual_deg:.4f} : "
                f"{actual_vel:.6f} : "
                f"{sim_time_ms}\n"
            )

            if i == 0:
                response = (
                    f"MOTOR_VEL: "
                    f"{motor_rpm:.4f}\n"
                    + response
                )

            try:
                client["socket"].sendall(
                    response.encode("utf-8")
                )

            except socket.error:
                client["socket"].close()
                client_sockets[i] = None


        # ----------------------------------------------------
        # 9. DEBUG
        # ----------------------------------------------------

        print(
            f"[Co-Sim] "
            f"sim={sim_time_ms} ms | "
            f"duty={duties[0]:+.3f} | "
            f"desired={desired_torques[0]:+.2f} Nm | "
            f"applied={applied_torques[0]:+.2f} Nm"
        )


# ============================================================
# CLEANUP
# ============================================================

finally:

    for s in server_sockets:
        s.close()

    for client in client_sockets:
        if client is not None:
            client["socket"].close()

    simulation_app.close()

    print("[Co-Sim] Application closed.")
