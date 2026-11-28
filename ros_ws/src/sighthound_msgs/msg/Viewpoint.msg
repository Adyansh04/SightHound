# A place to stand to inspect a ladder, and the views to take there.

# The trunk's pose in the map, facing the ladder: its centre, or for a station along a lying
# ladder the part square in front of it (along_m).
geometry_msgs/PoseStamped pose
# The body postures to take a view in, in order, as the adapter's presets name them ("neutral",
# "look_up", "look_down"). The robot walks on only from "neutral".
string[] postures
# Round the ladder from its footprint's long side, radians.
float32 bearing_rad
# Far enough back for the ladder's top to fit the look-up view (else 1 m from its footprint).
bool top_in_view
# Which of the views the ladder's stance needs this station serves, from 0; a lying ladder's views
# along its length count on after its two sides.
uint8 target
# A second choice for a view, listed after every first choice: the patrol walks there only when
# the first choice could not be reached.
bool alternate
# Where along the ladder's long side the station looks, m from its centre (0 for the centre): the
# patrol turns to that point of the newest fit, which moves as views refine it.
float32 along_m
# A close, square view of the ladder's label (the matched model's), for its inspection sticker and
# type plate.
bool label
