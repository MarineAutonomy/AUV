# Water Linked UGPS global (WGS84) position
# Locator or master depending on publisher topic.
# See demo.waterlinked.com/swagger WlSatellitePosition

std_msgs/Header header

float64 latitude
float64 longitude

# Compass / IMU heading [deg], -1 if unavailable
float64 orientation

# Course over ground [deg], -1 if unavailable
float64 cog

# Speed over ground [km/h], -1 if unavailable
float64 sog

# Horizontal dilution of precision, -1 if unavailable
float64 hdop

# Number of satellites, -1 if unavailable
float64 numsats

# GNSS fix quality (0 = no data / invalid)
float64 fix_quality

# "locator" or "master"
string source
