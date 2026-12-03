# One immutable camera step. header is the acquisition time of the frame where
# the feet were furthest apart, not its later confirmation time.
std_msgs/Header header
string run_id             # changes whenever the detector is reset
uint32 event_id           # unique within run_id, starting at 1
string foot               # L or R: the walker's ankle further right in the image
float32 prominence        # distance between the ankles in leg lengths, NOT a probability
string algorithm
