# One detected armor plate instance.
#
# color: armor plate color, enumerated below (no "unknown" placeholder).
# corners: exactly four image-plane points, in the order fixed by lecture 1
#   (2.6.2): 0 = left light-bar top, 1 = right light-bar top,
#            2 = right light-bar bottom, 3 = left light-bar bottom.
#   Coordinates are floating point pixels in the ORIGINAL image frame
#   (before any ROI crop / resize), z is always 0 and carries no meaning.

uint8 RED=0
uint8 BLUE=1

uint8 color
geometry_msgs/Point32[4] corners
