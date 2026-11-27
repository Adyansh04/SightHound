# A view of a ladder that no station serves, and why, as the last /ladders/viewpoints request
# found it.

# The side it would have shown, as the image index names sides: "front", "left", "back" or
# "right" (the camera within 45 deg of the ladder's long axis is front or back).
string side
# The top view from further back, not a near one.
bool top_in_view
# "no way in" (a spot to stand and see from that the robot cannot walk to), "blocked" (nowhere
# to stand with a clear view) or "taken" (its free spots serve other views).
string reason
