# Forecast origin and fixed tracking frame. Sample k is at stamp + (k+1)*step.
std_msgs/Header header
# Input track state time, which can be later than last_observation.
builtin_interfaces/Time source_stamp
builtin_interfaces/Duration step
ObstaclePrediction[] obstacles
