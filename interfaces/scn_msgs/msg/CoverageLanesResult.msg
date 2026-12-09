# Header and request_id are copied from the request.
std_msgs/Header header
uint64 request_id
uint8 SUCCESS=0
uint8 INVALID_POLYGON=1
uint8 INVALID_WORKING_WIDTH=2
uint8 PLANNING_ERROR=3
uint8 status
# Empty on failure. Ordered transversely, with a common reference direction.
CoverageLane[] lanes
