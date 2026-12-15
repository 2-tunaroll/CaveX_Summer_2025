# Live state of scripted experiment (scripts/experiment_runner.py).
# /experiment/status          10 Hz, running values for the current segment
# /experiment/segment_result  once per segment, its final values (same as summary.csv)
# Units as in summary.csv: effort is servo load as a fraction of rated torque.

Header header

uint32 exp_id               # 0 while waiting (no dataset folder yet)
string label
string state                # waiting | running | complete | aborted | interrupted

uint16 segment              # 1-based, 0 while waiting
uint16 segment_count
string phase                # stand | move | pause
string motion
uint16 rep
float32 elapsed_s           # time into this segment
float32 duration_s          # planned length of this segment

float32 cmd_vx              # commanded body velocity (m/s, rad/s)
float32 cmd_vy
float32 cmd_wz

float32 effort_mean         # sum over joints of time-averaged |load|
float32 effort_peak         # highest single-joint |load|
string effort_peak_joint
float32 overload_s          # joint-seconds at or above the near-stall threshold
float32 track_rms           # rad, all joints
float32 track_max           # rad
string track_max_joint

float32 roll_mean_deg       # NaN when no IMU data
float32 roll_std_deg
float32 pitch_mean_deg
float32 pitch_std_deg
float32 yaw_rate_mean       # rad/s, compare with cmd_wz
float32 rock_rms            # rad/s
float32 vib_rms             # m/s^2

float32 voltage_mean        # NaN when no servo diagnostics
float32 temp_max

float32 loadcell_mean       # raw NAU7802 ADC counts, not tared; NaN when no load cell data
float32 loadcell_std
