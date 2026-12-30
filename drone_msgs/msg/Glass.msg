# Panes of glass, or anything else the sensors cannot see, that the drone must not fly into.
#
# Pane i is an upright wall from starts[i] to ends[i], at every height. Only x and y are used.

std_msgs/Header header
geometry_msgs/Point[] starts
geometry_msgs/Point[] ends
