# Telemetry.msg
# Target angles (in deg) and velocities for a 5DOF + Gripper robot
        # Define the big-endian struct format string matching your C array offsets
        # > = Big Endian format
        # B = uint8_t (1 byte)
        # b = int8_t  (1 byte)
        # i = int32_t (4 bytes)
        # h = int16_t (2 bytes)
        # H = uint16_t(2 bytes)
        # x = padding/unused byte
    
        # Mapping structure layout from firmware source:
        # [0:3]   -> 3 Bytes: Minutes, Seconds, Cycle Index (B, B, B)
        # [3]     -> 1 Byte:  Joint ID (B)
        # [4:16]  -> 3 Int32s: Angle, Speed, Acceleration (i, i, i)
        # [16:32] -> 4 Int32s: Hall 1-4 B-Flux values (i, i, i, i)
        # [32:40] -> 4 Int16s: Hall 1-4 T values (h, h, h, h)
        # [40:44] -> 4 Bytes:  Hall 1-4 CRC Statistics (B, B, B, B)
        # [44:48] -> 2 Int16s: MRC 1 & 2 Duty Cycles (h, h)
        # [48:52] -> 2 Int16s: MRC 1 & 2 Measured Currents (h, h)
        # [52:72] -> 5 Int32s: Target Angle, Motor Period, Test Values 1-3 (i, i, i, i, i)

std_msgs/Header header
uint8[3] time
uint8 joint_id
uint32 angle
int32 speed
int32 acceleration
int32[4] hall_flux
int16[4] hall_temp
uint8[4] hall_crc
int16[2] mrc_duties
int16[2] mrc_currents
int32 target_angle
int32 motor_period
int32[3] test_values
