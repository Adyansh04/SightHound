# sighthound_orchestration

Behavior trees that compose Nav2, the robot adapter and canopy's world model into a patrol, on
BehaviorTree.CPP v4 (the library Nav2 links). `ament_cmake`, C++20.

The tree decides what happens and in what order. The skills decide how. Nothing here plans a path
or commands a joint: every leaf calls Nav2, canopy or the adapter and reports what they answered.

```mermaid
flowchart LR
    EXE["sighthound_bt_executor<br/>ticks the tree at 10 Hz"]
    EXE -- "NavigateToPose, TurnTo, TurnBy,<br/>ClearCostmaps" --> NAV["Nav2"]
    EXE -- "SetPosture" --> AD["adapter"]
    EXE -- "NextViewpoint, ReportViewpoint,<br/>ResolveTarget, CleanUpWorld,<br/>SaveWorld" --> WM["canopy"]
    EXE -- "LadderApproach, NextStation" --> LI["ladder index<br/>(/ladders/approach,<br/>/ladders/viewpoints)"]
    EXE -- "ObserveLadder" --> LL["ladder localizer<br/>(/ladders/observe)"]
    EXE -- "CaptureEvidence" --> ER["evidence recorder<br/>(/inspection/capture)"]
    DET["canopy detectors"] -. "queue counts" .-> EXE
    EXE -. "ZeroMQ, groot2_port" .-> G["Groot2 (on the host)"]
```

`nervros_executor` is the node a NervROS agent sends missions to. It checks a mission against the
catalog, loads it with the same leaves and macros, runs it, and reports what happens (below).

## Layout

| Path | What it is |
|---|---|
| `include/sighthound_orchestration/skills/`, `src/skills/` | One header and one source per skill. Leaves that belong together share a file: `motion_leaves` (turns), `world_model_leaves` (canopy). |
| `ros_action_node.hpp`, `skill_action_node.hpp`, `service_leaf.hpp` | The bases. `RosActionNode` owns goal handling, cancellation and the wait for the server. `SkillActionNode` adds the `success`/`message` result convention. `ServiceLeaf` is for a call that finishes in one tick. |
| `ports.hpp`, `port_types.hpp`, `yaw.hpp`, `view_target.*` | Ports used by more than one leaf, the `Station` (`x;y;yaw`) port type, the heading of a quaternion, and where a station looks on a ladder (no ROS). |
| `registration.hpp`, `src/registration.cpp` | Binds leaf classes to the names trees use. |
| `leaf_report.hpp` | What an executor reads off a leaf besides its status: the failure reason and the action server it drives. |
| `catalog.*`, `macro_library.*`, `mission_validator.*`, `xml_canonical.*`, `sha256.*`, `src/mission_checker.*`, `src/mission_args.*` | The library `sighthound_mission_validation`: what a mission may name and whether it may run. `mission_checker` walks the XML and `mission_args` holds the rules for names and argument values. No ROS. |
| `config/catalog.yaml`, `trees/library/` | The skills a mission may use, and the macro subtree each one runs. |
| `nervros_executor.*`, `src/nervros_mission.cpp`, `mission_observer.*`, `server_fleet.*` | The library `sighthound_mission_executor`: the NervROS mission executor (the node and its services in `nervros_executor.cpp`, one mission's loading, ticking, pausing and halting in `nervros_mission.cpp`), what it reports from a running tree, and the action servers a stop cancels. |
| `trees/missions/` | Trees for `sighthound_bt_executor`. |

Three libraries: `sighthound_bt_nodes` (the leaves), `sighthound_mission_validation` (catalog,
macros and the mission check) and `sighthound_mission_executor` (the NervROS executor).

## Leaves

| Leaf | Wraps | Ports |
|---|---|---|
| `NavigateToPose` | Nav2 `/navigate_to_pose` | In: `goal` as `"x;y;yaw"`, `frame_id`, `behavior_tree` (a path or `package://<package>/<path>`), `arrived_within_m` (0: always asks Nav2; else succeeds at once when the robot already stands that close to the goal, since Nav2's progress check fails a goal nearer than 0.5 m), `base_frame`. Out: `goal_yaw`. |
| `TurnTo` | Nav2 `/spin` | `yaw`, or `ladder` (an id on `/ladders`) and `along_m`, in `frame` (`map`), `base_frame` (`base_footprint`), `yaw_rate`, `slack_s`. Turns by the difference from the current heading, read from TF; with `ladder` it turns, from wherever the robot stands, to the ladder's point `along_m` from its centre on its newest fit (0.3 m away or more), so a walk that stopped off its station, or a refit since, still leaves it facing the ladder. |
| `TurnBy` | Nav2 `/spin` | `degrees` -180 to 180 (positive left), `yaw_rate`, `slack_s`. A relative turn, no TF. |
| `SetPosture` | `/adapter/set_posture` | `preset`: `neutral`, `look_up` or `look_down`. Succeeds when the adapter reports the attitude `settled`; fails with its message when the robot is walking or lying down. |
| `ClearCostmaps` | Nav2 costmap clear services | `timeout_s`, `global_service`, `local_service`. Always succeeds, so a retry loop never fails on it. |
| `NextViewpoint` | `/canopy/next_viewpoint` | In: `mode` (`frontier` or `coverage`), `retry_s`, `timeout_s`. Out: `goal`, `headings`, `viewpoint_id`, `room_id`, `outcome` (`viewpoint`, `stuck`, `done` or `error`). Fails on `done` or `error`, which ends a viewpoint loop. |
| `ReportViewpoint` | `/canopy/report_viewpoint` | `viewpoint_id`, `reached`. Always succeeds. |
| `ResolveTarget` | `/canopy/get_approach_pose` | In: `target` (object id, room or label), `room`, `standoff`. Out: `goal`, `yaw`, `target_id`. |
| `LadderApproach` | `/ladders/approach` | In: `ladder` (an id on `/ladders`, such as `L3`), `standoff` (0: from the ladder's height). Out: `goal`, `yaw`. |
| `ObserveLadder` | `/ladders/observe` | In: `ladder`, `reset` (start the fit over). Out: `stance` (`upright`, `lying` or `unknown`), `converged`. One view from where the robot stands; succeeds when no mask was found too, and fails only when no view could be taken. |
| `NextStation` | `/ladders/viewpoints` | In: `ladder`, `stations_max` (0: all the stance needs), `timeout_s`, `reached` (whether the last station was reached: a view not reached gets its second choice at the end of the loop; unset, second choices are skipped), `finished` (false: a pause halted the last station, which is handed on again). Out: `goal`, `yaw`, `along_m` (how far along the ladder's long side from its centre the station looks, for TurnTo), `postures` (`;`-separated), `station` (its index), `purpose` (`label` for the close view of the ladder's label, else `ring`), `outcome` (`station`, `done` or `error`). Asks once per ladder, then hands on one station a tick; fails on `done` or `error`, which ends a station loop. |
| `CaptureEvidence` | `/inspection/capture` | In: `ladder`, `station`, `posture`, `purpose` (`ring`, `label`, `approach`), `log_only`. Out: `code_found` (a readable label code among the frames). The robot must stand still in its posture. |
| `CleanUpWorld` | `/canopy/clean_up` | `timeout_s`. Takes out what canopy can tell is not an object, marked so a person can restore it. |
| `SaveWorld` | `/canopy/save` | `timeout_s` |
| `WaitForQueues` | latched `std_msgs/UInt32` topics | `topics` (`;`-separated, the detectors' queue topics; empty, the default, for every `/detector_<camera>/queue` on the graph, looked up again every tick so a detector that starts late counts), `timeout_s` (300), `discover_s` (10: with `topics` empty, how long to look for the first queue). Succeeds once every topic reads 0; a topic with no reading counts as not empty. |
| `Wait` | nothing | `seconds`, 0 to 60. |

Leaves that wrap an action server also take `server_timeout_s` (default 10.0): how long to wait for
the server to appear. Every port and its default is in the Groot2 palette,
`trees/sighthound_orchestration_nodes.xml`.

Action leaves send their goal on the first tick, answer RUNNING while it is in flight, and cancel
the goal when halted. A leaf that fails keeps the server's own reason (`failureText()`), which an
executor passes on to a planner.

## Skills and trees

A skill is a macro subtree in `trees/library/`, listed in `config/catalog.yaml`. Macros contain no
other macro, so a block shared by two (the heading loop of `LookAround` and `ExploreSite`) is
written out in both, as the station loop of `LocalizeLadder` and `InspectLadder` is.

| Skill | Macro | What it does |
|---|---|---|
| `ExploreSite` | `ExploreSite` | Walks to frontiers until the LiDAR map is closed, then to camera viewpoints until every part has been seen. At each heading it turns, tilts through `postures` and holds each for `keyframe_s`. Then waits up to 5 minutes for the detectors' queues to empty, cleans up and saves. Explores for up to 45 minutes. When viewpoints go unreached it turns half a circle and asks again. |
| `LookAround` | `LookAround` | Per heading of a queue of map yaws: `TurnTo` it, then `SetPosture` and wait `keyframe_s` for each posture, then back to neutral. An empty `postures` only turns. |
| `GoToLadder` | `GoToLadder` | `LadderApproach` (a ladder's id on `/ladders`, such as `L3`, with a `standoff`), `NavigateToPose`, then `TurnTo` the ladder. |
| `LocalizeLadder` | `LocalizeLadder` | `GoToLadder`'s steps, then two `ObserveLadder` views (level, nose up) there and at each of two `NextStation` stations 1 m from the ladder. Out: `stance`, `converged`. |
| `InspectLadder` | `InspectLadder` | `full`: the `NextStation` loop; at each station `TurnTo` the ladder, one `ObserveLadder` refit and `TurnTo` the refined fit, then per posture `SetPosture`, `CaptureEvidence` and an `ObserveLadder` refit, then back to neutral. `log_only`: `GoToLadder`'s steps and one `CaptureEvidence` with `log_only`. Out: `views`, `label_found`. |
| `GoToPose` | `GoToPose` | `NavigateToPose` to `x;y;yaw`, then `TurnTo` the heading. |
| `TurnInPlace` | `TurnInPlace` | `TurnBy` an angle. |
| `SetPosture` | `HoldPosture` | The `SetPosture` leaf; the macro has another name because a tree ID may not equal a leaf's. |

The adapter refuses to walk or turn while a posture other than neutral is held, so every tree that
tilts ends each heading at neutral.

`trees/missions/explore_site.xml` runs `ExploreSite` as a mission.

## Adding a skill

A skill is an action or service served by the package that owns that domain, plus a leaf here that
calls it. Anything that writes a velocity belongs in `sighthound_adapter`.

1. Define the action in `sighthound_msgs` (or use the owner's). Give the result a `success` and a
   `message` so the leaf can use the shared result judging.
2. Add the leaf, a header and a source under `skills/`, and list the source in `CMakeLists.txt`.
   - Derive from `SkillActionNode` for a `success`/`message` result. Write a constructor that names
     the action, `providedPorts()` and `fillGoal()`.
   - Derive from `RosActionNode` when the result is another shape, as Nav2's and `SetPosture`'s are.
   - Derive from `ServiceLeaf` and override `call()` for a call that finishes in one tick.
3. Register it in `src/registration.cpp` with `registerLeaf<OpenDoor>(factory, "OpenDoor", context)`.
4. To offer it to missions, add a macro under `trees/library/` (one `<BehaviorTree>` wrapped in one
   `Timeout`, and a `<TreeNodesModel>` entry that lists its ports) and a skill in
   `config/catalog.yaml` whose arguments are those ports and whose `max_duration_s` is that
   `Timeout`. `test_catalog_drift` fails when the two disagree, or when a macro uses a leaf the
   test does not know controls the base.
5. Rebuild, then regenerate the Groot2 palette from the workspace root:

```bash
ros2 run sighthound_orchestration sighthound_bt_node_model \
  src/sighthound_orchestration/trees/sighthound_orchestration_nodes.xml
```

Port descriptions become Groot2's tooltips, so write them for a tree author. `test_node_model`
fails if the palette drifts.

## Run a tree in simulation

With the simulator, the adapter, Nav2 and canopy up (`use_sim_time:=true`):

```bash
ros2 launch sighthound_orchestration bt_executor.launch.py \
  tree:=missions/explore_site.xml use_sim_time:=true
```

The executor registers the macros in `trees/library` (`library_dir`), ticks the tree at
`tick_rate_hz`, and exits with 0 when it succeeds, 1 when it fails and 130 when interrupted. With
`groot2_port` set (0, off, by default: it binds every interface without authentication) it
publishes the tree to Groot2 there. Parameters are in `config/sighthound_bt_executor.yaml`.

## NervROS mission executor

`nervros_executor` runs one mission at a time for the NervROS agent. A mission is a behavior tree of
`SubTree` steps, each a skill of the catalog. The executor checks it before anything is loaded (the
SHA-256 the operator approved, the allowlist, the limits) and then ticks it on the leaves above.
The contract is in `ros_ws/src/nervros/docs/executor.md`.

```bash
ros2 launch sighthound_orchestration nervros_executor.launch.py use_sim_time:=true
```

With the simulator, the adapter, Nav2 and canopy up. Names are relative to the node, so under
`/nervros_executor`:

| Interface | Type | What it does |
|---|---|---|
| `~/execute_mission` | `nervros_interfaces/action/ExecuteMission` | Runs a mission (`mode` 0), only checks and loads it (1), or runs it with stand-in leaves that wait and move nothing (2). Rejects a second mission while one runs. |
| `~/validate_mission` | `nervros_interfaces/srv/ValidateMission` | The checks of `execute_mission` without the hash: diagnostics, the tree's hash and its worst-case duration. |
| `~/get_catalog` | `nervros_interfaces/srv/GetCatalog` | The catalog as JSON, the Groot2 node model and the catalog version. |
| `~/stop_all` | `nervros_interfaces/srv/StopAll` | Halts the mission and cancels every goal on every server in `stop_action_servers` and `agent_action_servers`. Safe at any time. |
| `~/pause_mission` | `nervros_interfaces/srv/PauseMission` | Halts the running step and holds the leaves; resuming runs that step again. Ends the mission after `max_pause_s`. |
| `~/robot_state` | `nervros_interfaces/msg/RobotState` | Transient local, on change and at 1 Hz: mission and step, `base` held, paused, stopped. `can_move` is false only while a stop is under way. |
| `~/heartbeat` | `nervros_interfaces/msg/Heartbeat` | Beats of the agent. A goal is stopped when its client's beats stop for its `heartbeat_timeout_s`; a goal with none (0 or not finite) gets `max_heartbeat_timeout_s`. |

The goal's `max_duration_s` is the watchdog; with 0 it is the mission's worst case times
`watchdog_factor`, never above `max_duration_cap_s`. The result carries the outcome, the failing
leaf's path and its server's words, and what the steps handed on as `outputs_json`. The only
resource is `base`. The posture goes through `/adapter/set_posture`, so a stop cancels the posture
goal and the adapter's own watchdog stops the motion.

Parameters are in `config/nervros_executor.yaml`; the ones worth knowing:

| Parameter | What it does |
|---|---|
| `stop_action_servers`, `agent_action_servers` | The servers `stop_all` cancels, as `/name:type`: the leaves' (Nav2, the adapter) and those NervROS's own motions use. |
| `max_duration_cap_s` | The longest mission, 3600 s so that one `ExploreSite` fits. A mission whose worst case is longer is refused. |
| `max_tree_depth`, `max_tree_nodes`, `max_tree_steps`, `max_xml_bytes` | The size limits a mission is checked against. |
| `max_heartbeat_timeout_s` | The most an agent may ask for as its deadman timeout. |
| `groot2_port` | Groot2 live monitoring; 0 (off) by default. |

## Python

The two launch files are Python, as ROS 2 launch files are; everything else is C++.

## Tests

```bash
colcon test --packages-select sighthound_orchestration
```

| Test | What it checks |
|---|---|
| `test_catalog_drift` | The catalog, the macro library and the registered leaves describe one robot. |
| `test_tree_loads` | Every shipped tree loads with the registered leaves and macros. |
| `test_node_model` | The checked-in Groot2 palette matches the registered leaves. |
| `test_mission_validator` | What a mission may say, against the real catalog and library. |
| `test_action_leaf` | `SetPosture` against a stand-in adapter, `WaitForQueues` against stand-in detectors, the stop and pause gates. |
| `test_navigate_to_pose` | The words for why Nav2 did not reach a goal. |
| `test_view_target` | The point of a ladder a station looks at, and the heading that faces a point. |
| `test_mission_observer` | The events, running step and failure the executor reads off a ticking tree. |
| `test_nervros_executor` | The executor node: catalog, validation, refusals, a dry run, a stop and its state. |
