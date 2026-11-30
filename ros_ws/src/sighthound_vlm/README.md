# sighthound_vlm

A vision-language model's say where geometry cannot tell. `stance_checker` asks a model the
stance of a ladder whose shape left it unknown after its local fit: from the localizer's crop
round the ladder's mask, "standing, leaning or lying?". `ladder_index` takes the answer only for
a ladder whose stance is still unknown, so a model never overrides the geometry. And only a
stance from the ladder's shape lifts its keepout, so a model's "upright" never lets the robot
walk over a fallen ladder.

Python because it is a client of model servers and APIs (CLAUDE.md: the OpenAI client and other
model clients are Python).

## Running

Two providers can answer (`provider` in `config/stance_checker.yaml`):

| Provider | Model | Needs |
|---|---|---|
| `local` | Qwen3.5-9B on the model server where the GPU is (llama.cpp, `127.0.0.1:18081`, the agent's local model) | the model server |
| `openai` | a vision model of your OpenAI account (`https://api.openai.com/v1`) | `api_key_file` |

Keys are read from their file and never logged. Requests ask the server for JSON that matches the
answer's schema (`response_format`, strict). `max_requests` caps what one run asks. Then:

```bash
ros2 launch sighthound_vlm vlm.launch.py use_sim_time:=true
```

## Node

| Direction | Name | Type |
|---|---|---|
| Sub | `/ladders/crops` | `sighthound_msgs/LadderCrop`: a localizer view's crop round a ladder, with the fit's stance and views |
| Sub | `/ladders` | `sighthound_msgs/LadderArray`, latched |
| Pub | `/ladders/vlm_stance` | `sighthound_msgs/LadderArray`, latched: one entry per ladder answered (id, stance, confidence, `stance_source` VLM) |

A ladder is asked about once its fit has two views or more and still no stance, at most three
times; an answer counts at a confidence of 0.8 or more. "standing" and "leaning" are upright.

## Configuration

`config/stance_checker.yaml`: the server's URL and model name, an optional key file (never
logged), the timeout, when to ask and which answers count (with how they were measured), and
where requests are logged.

## Logs

Every request leaves `<log_dir>/<start time>/<ladder>-<n>.jpg`, the crop, and `<ladder>-<n>.json`:
the camera and stamp of the crop, the server, model, prompt, reply, stance, confidence, whether it
was taken, any error and how long it took. Each start of the node has its own folder, as ladder
ids restart at L1 every run. A run's answers can be replayed from these without the network.

## Tests

```bash
colcon test --packages-select sighthound_vlm
```

runs `test_vlm_client` (the request, reading replies of every shape, which answers count, a stub
server: the answer, the key sent only when given, a failing, slow or absent server) and
`test_stance_checker` (a failed request frees its ladder to be asked again; the log goes to a
folder per run).
