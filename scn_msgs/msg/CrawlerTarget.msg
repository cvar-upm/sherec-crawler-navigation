
# Definition of a target point and movement

# This are binary masks for mode field
uint16 INVALID=0
uint16 REACH=1 # This is the basic mode
uint16 PASS=2 # Alternative is STOP
uint16 CUTTING=4
uint16 BACKWARD=8

uint16 mode
geometry_msgs/Pose pose

