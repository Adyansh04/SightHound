# sighthound_msgs

Sighthound's interfaces.

| Interface | What |
|---|---|
| `action/CaptureEvidence` | The evidence of one view of a ladder: the sharpest frame of a burst from each camera saved with a JSON sidecar, searched for the label's code; the evidence ids and the best code seen; served by `sighthound_inspection`'s `evidence_recorder` on `/inspection/capture` |
| `action/ObserveLadder` | One view of a ladder from close by, by its id (or `reset` to start over): the ladder after the view (pose, size and stance from the local fit), the points it added, and what each camera saw; served by `sighthound_perception`'s `ladder_localizer` on `/ladders/observe` |
| `action/SetPosture` | The standing B2's body attitude and height, or a preset (`neutral`, `look_up`, `look_down`); served by `sighthound_adapter` |
| `msg/InspectionEvent`, `msg/CodeSighting` | One step of an inspection on `/inspection/events`: evidence saved (ids, station, posture, purpose, the codes seen with their quality and map position) or a ladder logged without inspection |
| `msg/LadderCrop` | A camera frame's region round a ladder's mask from one localizer view, with the fit's stance and views, on `/ladders/crops`: what `sighthound_vlm`'s `stance_checker` shows a vision-language model when the shape cannot tell the stance |
| `msg/Ladder`, `msg/LadderArray` | The semantic map's ladders on `/ladders`: id (`L1`, ...), canopy's object id, class, confidence, footprint pose and box, sightings, stance (unknown, upright or lying) with its confidence and source (shape or VLM), and where pose and size come from (canopy's map or the local fit, its views and convergence, a height that is only a lower bound, its doubts: not confirmed, possibly two ladders); published by `sighthound_perception`'s `ladder_index` |
| `srv/LadderApproach` | Where to stand to inspect a ladder, by its id: canopy's approach pose at a standoff set by the ladder's height; served by `ladder_index` on `/ladders/approach` |
| `srv/LadderViewpoints`, `msg/Viewpoint` | Where to stand to inspect a ladder, by its id: up to `max_stations` stations round it, free in the global costmap with a clear view, chosen for its stance, each with the postures to look in, in walking order; served by `ladder_index` on `/ladders/viewpoints` |
