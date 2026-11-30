# One immutable camera ankle-lift candidate. header is the peak frame acquisition
# time, not its later confirmation time. L/R are anatomical sides of the walker.
std_msgs/Header header
string run_id             # changes whenever the detector is reset
uint32 event_id           # unique within run_id, starting at 1
string foot               # L or R
float32 prominence        # normalized image-height amplitude, NOT a probability
string algorithm
