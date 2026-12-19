# One immutable camera step. header is the acquisition time of the frame the step
# is timed at, not its later confirmation time. What is timed and measured depends
# on the algorithm: foot_motion takes the landing of the foot, ankle_spread the
# moment the feet were furthest apart.
std_msgs/Header header
string run_id             # changes whenever the detector is reset
uint32 event_id           # unique within run_id, starting at 1
string foot               # L or R: the foot that moved, or the ankle further right in the image
float32 prominence        # fastest foot motion in shank lengths per second, or distance between
                          # the ankles in leg lengths; NOT a probability
string algorithm
