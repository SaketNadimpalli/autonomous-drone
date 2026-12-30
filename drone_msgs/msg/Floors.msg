# The floors of the house, which one the drone is on, and the lidar map of each.

std_msgs/Header header
uint32 number                       # the floor the drone is on. 1 is where it first took off
bool between                        # it is on the stairs: no floor's map fits there. The number
                                    # is still that of the floor it came from
float32[] levels                    # m, how high each floor is above the first
nav_msgs/OccupancyGrid[] maps       # of each floor. Empty for a floor it has not been on yet
