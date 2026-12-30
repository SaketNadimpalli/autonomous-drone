# Stairs the drone may fly along, marked by hand.
#
# Stairs i go straight from feet[i], where the first step begins, to heads[i], where the last one
# ends. The z of each is the height of its floor above the first floor, in metres.

std_msgs/Header header
geometry_msgs/Point[] feet
geometry_msgs/Point[] heads
uint8[] steps                       # how many steps each has, or 0 if that is not known
float32 width                       # m, of the stairs. Their sides count as walls
float32 landing                     # m, how far the lane goes on past both ends
