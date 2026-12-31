# A moving planar obstacle. State is expressed at the array header time.
uint64 id
geometry_msgs/Point center
geometry_msgs/Vector3 velocity
# Circular equivalent footprint, metres. Height is unobserved.
float64 radius
# Row-major covariance of [x, y, vx, vy], conditional on the supplied TF.
float64[16] covariance
builtin_interfaces/Time last_observation
bool coasting
