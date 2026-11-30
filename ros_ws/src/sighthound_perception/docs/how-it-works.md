# How the perception package finds and fits ladders

Longer notes behind [the package README](../README.md): how a ladder gets into the map, how it is
fitted from close by, and where the robot stands to inspect it. Values are in `config/`, each
with how it was tuned.

## How a ladder gets into the map

1. canopy takes a keyframe per camera and view: the base still for `settle_s`, the camera
   holding its view (a posture's tilt counts), and the view new against the camera's recent
   keyframes (10 deg turned or 0.3 m moved). It keeps the keyframe's depth and poses.
2. The camera's detector queues the keyframes and asks SAM 3.1 about each in turn, so the robot
   walks on while the model works; `/detector_<camera>/queue` says how many wait.
3. canopy lifts each mask with the keyframe's depth (0.25 to 4.5 m), drops points inside the
   B2's own body box, and associates it with the objects nearby; a second sighting confirms it.
4. `ladder_index` republishes the confirmed ladders on `/ladders`, less objects too small to be a
   ladder (fragments and false detections), each with its stance from the box's shape. A ladder
   once listed stays listed while canopy still has its object, even when the label flips to a
   look-alike (`tripod`, `hand truck`) or the box shrinks: it then has no stance, so its floor stays
   keepout, and the log says so once. A track that sits on another of the same matched model
   (centres within half the ladder's width, headings equal modulo pi) is the same ladder tracked
   twice: the higher id is left out of `/ladders` but keeps its keepout.
5. Near a ladder, each `/ladders/observe` goal adds one view to its local fit (below);
   `ladder_index` puts the fit's pose, size and stance over canopy's.

## The local fit

canopy's box is rough: its centre is 0.1 to 0.3 m off, its heading follows the walls, not the
ladder, and its sides are 0.2 to 0.3 m too long. `ladder_localizer` refines it from where the robot
stands, one `ObserveLadder` goal per station:

1. It waits for frames taken after the robot settled, from each camera of
   `config/ladder_localizer.yaml` (the level front camera with depth from the lidar, and the
   RealSense D455 on top of the lidar, `top_depth`, with its own). A colour frame and its depth
   frame must lie within `max_pair_s` of each other.
2. SAM 3.1 segments each colour frame with the detector's phrases. Of the masks, the one whose
   depth lies nearest the ladder's current centre is the ladder's.
3. The depth inside the mask, eroded by 3 px, becomes points in the map. Per camera, points
   further than the nearest 5 % plus 1.3 m are what was seen through the ladder; points within
   5 cm of the floor are the floor; points far from canopy's centre are another object.
4. The footprint is the smallest box whose sides are the 1-99 % extents of the points below 1.2 m.
   The height comes from the level camera's mask top, cast above the footprint's centre; when every
   view cut the top, it comes from the points and is only a lower bound.
5. The stance is the shape rule (`config/stance.yaml`) on the fit, once two views added points.
   The fit is converged when two views in a row, each taken 0.5 m or more from the last, moved it
   under 5 cm, 5 deg and 10 % (`converged_*`). No mask in two views, or
   a fit too small for a ladder, flags it not confirmed; a ladder not lying with a footprint wider
   than one ladder flags it possibly two.
6. The shape match names the ladder's model in the asset library (`models_dir`: build.py's
   manifests and their `surface` samples). Every sound model is fitted to the points by ICP from
   the footprint (heading, position, a tilt for leaning types); the score is the points' mean
   distance to its surface plus a share for its surface a camera had in view with no point near
   it. A model is named only when it fits within `match.max_error_m`, the best with other facts
   scores `match.min_margin_m` worse, and cameras saw the ladder from two places; otherwise
   `model` stays empty. The name, its error and margin, and where the model sits go out with the
   fit (`model`, `model_error`, `model_margin`, `model_pose` on `/ladders`). The thresholds and how
   they were measured are in `config/ladder_localizer.yaml`.

## Where to stand

`/ladders/viewpoints` answers where to inspect a ladder from. Of 24 candidates round its footprint
(8 bearings 45 deg apart from its long side, each 0.8 m from the footprint, at the standoff that
puts the top in the look-up view, and 1.2 m from the footprint for a near view where the first ring
is blocked), it keeps those where the robot's footprint (1.2 x 0.6 m plus 0.05 m each side, turned
to face the ladder) covers no lethal cell of the global costmap and whose line of sight to the
ladder is clear, then takes what the stance needs: upright or unknown, the front, a side, the top-
in-view station, the back and the other side (looking down, level and up at each near one); lying,
both long sides (level, then down), its ends (level, then down), and more along the sides every
`lying_step_m` (1.0 m) out to its ends, square to the part in front of each. A blocked bearing takes
the nearest free one within 45 deg. A view takes a station whose sight line passes no wall close by
the ladder first (no lethal cell from 0.5 to 0.2 m outside its box), then one where the footprint is
free at every heading (the robot can turn on the spot there to face the ladder), and the others only
where none of those serves it; the stations along a lying ladder need room to turn. Round a box no
converged local fit has settled, the near stations keep 0.15 m further back.

Only candidates the robot can walk to stay: a flood fill from where it stands over the global
costmap, its centre crossing no inscribed cell (`reach_*`), drops the others as out of reach,
and the station with the shortest walk comes first in the walking order. A ladder in a corner, whose views'
45 deg windows find fewer than `fill_to` (3) stations, gets its missing views filled from any free
side, farthest from the stations so far first; a lone free spot gives its views at 17 deg either
side too, and the ladder is flagged `one_viewpoint` (NEEDS_REVIEW at best). Each view left without a
station goes out on the ladder in `/ladders` (`gaps`: the side, and why: no way in, blocked, or
taken by another view), for the image index and the protocol. After the first choices come second
choices, one per view (`alternate`, with its view's number in `target`), which the patrol walks to
only for a view whose first choice it could not reach.

For a full inspection (all the stance's stations) of a ladder whose model the localizer named, one
more first choice looks closely at its label (`label` on the station): the model's label box,
placed on `/ladders` as `label_position` and `label_normal`, seen square from `label_gap_m`
(0.5 m, camera to label), level and nose up, or nose down for a label lower than
`label_look_down_below_m` (0.55 m); where that spot is blocked, it swings round the label
`label_swing_rad` either way, then steps `label_step_m` back. It serves none of the stance's views,
so the gaps and the one-viewpoint flag stay as they were; the patrol takes its views with the
purpose `label`.
