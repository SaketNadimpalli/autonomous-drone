# The 3D map as a block of small cubes. voxels.py in drone_voxels explains how it is made.
#
# Both arrays hold one bit per cube, in the order x, y, z with z changing fastest, and with the
# first cube in the highest bit: numpy's packbits. A cube in neither has not been seen.

std_msgs/Header header
geometry_msgs/Point corner      # lowest corner of the first cube, m
float32 size                    # side of a cube, m
uint32[3] shape                 # number of cubes along x, y and z
uint8[] solid
uint8[] free
