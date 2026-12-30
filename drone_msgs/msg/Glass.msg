# Panes of glass, or anything else the sensors cannot see, that the drone must not fly into.
#
# Pane i is an upright wall from starts[i] to ends[i], from the floor to the ceiling. The z of both is
# the height of the floor it stands on, above the first floor.

std_msgs/Header header
geometry_msgs/Point[] starts
geometry_msgs/Point[] ends
