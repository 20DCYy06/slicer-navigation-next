# Private read-only geographic reference for navigation.
std_msgs/Header header
uint64 version
bool ready
float64 origin_latitude_deg
float64 origin_longitude_deg
float64 origin_ellipsoid_height_m
geometry_msgs/Pose2D map_from_enu
float64 max_site_radius_m
duration max_fix_age
# Latest covariance-qualified GNSS observation at base_link, in map.
time verification_stamp
float64 verification_x
float64 verification_y
float64 verification_variance_m2
