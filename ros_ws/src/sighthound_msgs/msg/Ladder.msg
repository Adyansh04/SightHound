# One ladder of the semantic map, as canopy has confirmed it (two sightings or more).

# Stable for the run: L1, L2, ... in the order the ladders were first confirmed.
string id
# canopy's object id ("O12"), for its services.
string object_id
# What it is: canopy's label ("ladder") until a finer class is known.
string class_name
# canopy's confidence in the label, 0 to 1.
float32 confidence
# The footprint's centre and heading in the map, z at the middle of its height.
geometry_msgs/Pose pose
# Its box along that heading: length, width and height, metres.
geometry_msgs/Vector3 size
# Separate sightings so far, and when it was first and last seen.
uint32 observations
builtin_interfaces/Time first_seen
builtin_interfaces/Time last_seen

# Fallen or upright: from the box's shape (height against its longest floor side), or from a
# vision-language model when the shape cannot tell. Leaning ladders count as upright.
uint8 STANCE_UNKNOWN=0
uint8 STANCE_UPRIGHT=1
uint8 STANCE_LYING=2
uint8 stance
# 0 to 1: how clearly the shape (or the model) decided; 0 while unknown.
float32 stance_confidence
uint8 STANCE_FROM_SHAPE=0
uint8 STANCE_FROM_VLM=1
uint8 stance_source
# Where pose and size come from: canopy's map (rough, its yaw along the walls), or the local fit
# made near the ladder (ladder_localizer).
uint8 POSE_MAP=0
uint8 POSE_LOCAL=1
uint8 pose_source
# Stations the local fit used, and whether its last station left the fit unchanged.
uint8 local_views
bool converged
# True when no view saw the ladder's top: size.z is then a lower bound.
bool height_is_lower_bound
# Doubts the local fit raised (bits; 0 for none): no mask of it from close by in two views or a
# fit too small for a ladder (not confirmed), or a ladder not lying with a footprint wider than
# one ladder (possibly two). Either makes the ladder NEEDS_REVIEW at best.
uint8 FLAG_NOT_CONFIRMED=1
uint8 FLAG_POSSIBLY_TWO=2
uint8 local_flags
# The views no station serves and why, from the last /ladders/viewpoints request (none before
# one), and whether its stations all stand at one spot (a ladder in a corner): one viewpoint makes
# it NEEDS_REVIEW at best.
sighthound_msgs/ViewGap[] gaps
bool one_viewpoint
# The asset library's model the local fit's points match by shape (ladder_localizer): its name,
# empty while none fits within the localizer's limit or another with other facts fits nearly as
# well; the points' trimmed mean distance to its surface (m); how much worse the best model with
# other facts fits (m); and where the model's own frame sits in the map.
string model
float32 model_error
float32 model_margin
geometry_msgs/Pose model_pose
# The matched model's label (its manifest's part box `label`) in the map: its centre, m, and the
# outward normal of its face (unit length; zero while no model with a label is named). The ladder
# index puts a close station in front of it.
geometry_msgs/Point label_position
geometry_msgs/Vector3 label_normal
