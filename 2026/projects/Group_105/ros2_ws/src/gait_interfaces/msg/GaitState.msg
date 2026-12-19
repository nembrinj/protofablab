# Camera measurement at the latest processed frame's acquisition time.
# Stream silence is detected independently; old frames are never re-stamped.
std_msgs/Header header
string run_id
string model
string algorithm
bool pose_detected
bool legs_visible         # enough of the legs inside the image for the algorithm to count:
                          # foot_motion one ankle, ankle_spread both knees and both ankles
uint32 steps              # confirmed candidates since run_id began; includes pauses
float32 cadence_spm       # rolling interval cadence; NaN until known or after a gap
float32 time_since_last_step_s  # NaN before a candidate; with ankle_spread also after tracking loss
