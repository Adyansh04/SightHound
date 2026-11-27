# A label code seen in an evidence frame.

# "apriltag" (36h11), "aruco" (6x6) or "qr".
string type
# The tag's id, which indexes the ladder list; -1 for a QR code.
int32 id
# A QR code's text when it decoded (ladder id and next inspection date), else empty.
string payload
# How well it was seen: pixels per cell (or QR module) and degrees off facing the camera.
float32 px_per_cell
float32 skew_deg
# Enough pixels per cell and little enough skew for a reliable read.
bool readable
# The frame it was seen in ("L3-007").
string evidence_id
# Where the label is in the map, when depth reached it.
bool has_position
geometry_msgs/Point position
