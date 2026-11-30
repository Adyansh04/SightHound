# The agent: NervROS on the B2

NervROS is the agent the operator talks to. It reads the robot through ROS 2, keeps track of the
site through canopy's world model, and turns requests ("explore the site", "go to the timber
stack", "walk to ladder L3") into missions of the B2's own skills, which the mission executor in
`sighthound_orchestration` checks and runs. NervROS never commands the motors. Its desktop app
shows the map, the robot, canopy's coverage and objects, and every camera with SAM 3.1's ladder
boxes, in a Rerun viewer beside the chat.

NervROS lives in `ros_ws/src/nervros`; everything that fits it to the B2 is in this repository:

| File | What it says |
|---|---|
| `ros_ws/src/sighthound_bringup/config/nervros/nervros.toml` | The profile: the graph, the five cameras and their detectors, the world model's topics, the viewer's layers, the executor's interfaces, the named places, the ladder tools |
| `ros_ws/src/sighthound_bringup/config/nervros/models.toml` | The models: OpenAI's in every role (Luna chats, Sol reviews, Terra confirms), under a 60 USD budget |
| `ros_ws/src/sighthound_bringup/config/nervros/review/` | The ladder review: the DGUV 208-016 checklist, the verdict rules, the prompts, the tag register, the protocol's texts |
| `ros_ws/src/sighthound_bringup/config/nervros/site.md` | The persona: what the robot is, its skills, cameras and site |
| `ros_ws/src/sighthound_bringup/config/nervros/eval/site.toml` | The site run as an eval suite: explore, list the ladders, walk to places and a ladder |
| `ros_ws/src/sighthound_orchestration` | The mission executor (`nervros_executor`), the skill catalog and the trees |

## Contents

1. Running
2. Skills and places
3. The recorded site run
4. Models
5. The ladder review

## 1. Running

The local model, in llama.cpp on port 18081 (NervROS's script; it downloads nothing when the
weights are in the Hugging Face cache):

```bash
LLM_PORT=18081 ros_ws/src/nervros/scripts/local-llm.sh start
```

The stack with the semantic map and the executor, against the simulator, with SAM 3.1 running
(the semantic map guide):

```bash
ros2 launch sighthound_bringup bringup.launch.py sim:=true semantic_map:=true executor:=true
```

NervROS, built in the stack container (its README: the interface overlay with `sighthound_msgs`
and `canopy_msgs`, then cargo), with the app or the command line:

```bash
cd ros_ws/src/nervros
export NERVROS_EXTRA_IDL_PACKAGES="sighthound_msgs;canopy_msgs"
./scripts/build-overlay.sh ../sighthound_msgs ../canopy/canopy_msgs
source scripts/ros-env.sh
cargo run -p nervros-gui -- --profile ../sighthound_bringup/config/nervros/nervros.toml
cargo run -p nervros-cli -- --profile ../sighthound_bringup/config/nervros/nervros.toml chat
```

The profile starts observe-only and supervised: arm the robot in the app, then each mission is
shown and runs once approved.

## 2. Skills and places

The executor's catalog (`sighthound_orchestration/config/catalog.yaml`): `ExploreSite` (explore
from scratch and save the semantic map, 30 to 45 minutes), `GoToLadder` (a ladder's id on
`/ladders`), `GoToPose` (a pose in the map frame, which named places become), `TurnInPlace`,
`LookAround` and `SetPosture`. The places are site_flat's: `start`, `timber_stack`,
`north_opening`, `scaffold_tower`, `east_opening`, `big_bags` and `block_pallets`, each about a
metre clear of ladders and columns; the map's origin is where the robot started.

## 3. The recorded site run

`tests/sim/run.sh <world> <seconds> agent_run` starts the simulator and the stack with the
executor, then `tests/sim/agent_run.py`: the app on a virtual display, recorded to
`agent_gui.mp4`, while `nervros-cli eval` plays the suite with every request approved (on a
simulator only). The local model server must be up first; `RECORD=true` also records RViz beside
the simulator's chase camera.

```bash
RECORD=true tests/sim/run.sh site_flat 6000 agent_run
```

The viewer draws with Mesa's software Vulkan on the virtual display; the app needs no GPU.

## 4. Models

Each role tries its models in order and moves on when one is over a limit, refuses or fails.
Every role runs on OpenAI: Luna (`gpt-6-luna`) holds the conversation with Terra behind it, both
without reasoning, since Chat Completions takes tools only then; the ladder review screens with
Sol (`gpt-6.2-sol`, about 0.35 USD a ladder) and Terra (`gpt-6.1-terra`) confirms. The key is a
file outside the repository (`~/.config/sighthound/openai.key`), named in `models.toml`;
without it the agent has no model. NervROS stops at 60 USD, counted in
`~/.config/nervros/sighthound-openai-spend.json`.
`nervros-cli models` lists every role's chain and what each model used today.

## 5. The ladder review

After a ladder's inspection views, `ReviewObject` (a mission step) or `review_object` (a tool)
reviews its evidence: vision models answer the checklist's questions on crops of the saved
frames, two independent image sets per height band, a closer look where a model asks for one,
and a second model before any PASS. Fixed rules, not the models, give the verdict: PASS, FAIL or
NEEDS_REVIEW, with the reasons. A verdict comes only from the review's tools.

- The app shows each model call in the chat as it runs, the newest run's ladders in the Review
  tab, and per ladder a page with why it is not a PASS, the checklist, the label and every frame
  by side and posture. A NEEDS_REVIEW item can be settled there by a named operator; a FAIL
  cannot be turned into a pass.
- Pins above each ladder on `/inspection/markers` take the verdict's colour (the Verdicts
  layer); `/inspection/verdicts` carries the verdicts as JSON.
- Everything is kept in `<run>/review/<ladder>/`: each call's log and crops, the findings, the
  verdict and the decisions. A review runs again from its logs without the network.

From the command line, in the stack image (the run's folder as the recorder wrote it):

```bash
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --object L3
```

```bash
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --replay
```

```bash
nervros-cli --profile ros_ws/src/sighthound_bringup/config/nervros/nervros.toml review data/runs/<run> --export --lang de
```

`--export` writes the protocol, a printable sheet per ladder after the DGUV control sheet, to
`<run>/review/protocol-de/` and seals the evidence in `review/evidence.sha256`; `--verify` names
any file changed since. `tests/eval/score.py` scores a dataset run's verdicts against the
simulator's truth and fails on any ladder marked PASS that the truth does not pass.
