# All armor plates found in one input frame.
#
# Contract:
#   * exactly one message per valid input frame (never batch several frames);
#   * header is the input image header passed through unchanged (stamp is the
#     camera exposure time, not the detection time);
#   * a valid frame with no target publishes an EMPTY armors array.

std_msgs/Header header
Armor[] armors
