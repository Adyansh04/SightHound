# A camera frame's region round a ladder's mask, from one view of ladder_localizer, for a
# vision-language model to tell the ladder's stance when its shape cannot (/ladders/crops).

# The frame's stamp and camera frame.
std_msgs/Header header
# The ladder's id on /ladders ("L3"), and the camera ("front_optical").
string ladder_id
string camera
# The region: the mask's box widened by a quarter of its size on each side, in the frame's own
# encoding.
sensor_msgs/Image image
# The local fit's stance after this view (sighthound_msgs/Ladder STANCE_*), and its views.
uint8 stance
uint8 views
