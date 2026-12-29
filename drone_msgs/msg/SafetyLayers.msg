# Where the drone can safely fly: a stack of flat maps, one for each flying height.
#
# The values are those of the safety map: -1 not seen yet, 0 to 90 free (higher is closer to
# something solid), 100 blocked. And -2 is hidden: the lidar has seen nothing there, but the camera
# has not looked at this height yet. Routes may be planned through it, but not flown. The order is layer, row, column, from the lowest layer up.

std_msgs/Header header
nav_msgs/MapMetaData info       # of every layer. Heights are not in it
float32 lowest                  # height of the first layer, m
float32 spacing                 # between two layers, m
uint32 layers
int8[] data
