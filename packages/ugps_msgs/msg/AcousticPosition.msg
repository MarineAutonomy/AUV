# Water Linked UGPS acoustic locator position
# Relative to topside master electronics (meters).
# See https://docs.waterlinked.com/underwater-gps/integration/api/
# and demo.waterlinked.com/swagger

std_msgs/Header header

# Acoustic coordinates [m]
# x, y: horizontal relative to master electronics
# z: depth relative to master electronics (positive down, meters)
float64 x
float64 y
float64 z

# Position accuracy estimate [m]
float64 std

# True when the UGPS reports a valid acoustic fix
bool position_valid

# Per-receiver diagnostics (length typically 4)
float64[] receiver_distance
float64[] receiver_rssi
float64[] receiver_nsd
float64[] receiver_valid

# "filtered" or "raw"
string source
