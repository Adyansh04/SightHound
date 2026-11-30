# sam3_inference

SAM 3.1 open-vocabulary instance segmentation in C++ with TensorRT, served as a ROS 2 service:
an image and a list of phrases in, one mask per instance out. It depends on no other package of this
repository, so this folder (with `sam3_inference_msgs` beside it) can move to a repository of its
own. canopy's detector calls it, and so do `ladder_localizer` and `semantic_masks` of
`sighthound_perception`.

## Node

`sam3_segmentation` (component `sam3_inference::Sam3SegmentationNode`, executable
`sam3_segmentation_node`) answers `segment_objects` (`sam3_inference_msgs/srv/SegmentObjects`).
A request carries the image, or leaves it empty to take the newest frame of `image_topic`, and the
phrases; the answer holds each instance's phrase, score, box and `mono8` mask cropped to the box,
phrases in request order and the best first within each.

SAM 3.1's image detector runs as three TensorRT engines: the image encoder once per request, the
text encoder once per new phrase (its features stay on the GPU), and the decoder once per phrase.
The engines take about 2.6 GB of GPU memory.

## Parameters

In `config/sam3_segmentation.yaml`. The ones worth knowing:

| Parameter | Meaning |
|---|---|
| `model_dir` | The ONNX graphs from `scripts/export_sam3.py`. |
| `engine_dir` | Where engines are built from the graphs on the first start on a GPU (minutes), and again when a graph or the TensorRT version changes. |
| `precision_suffix` | `.bf16` for the graphs exported with `--bf16 --suffix .bf16`. |
| `min_score` | Instances under it are left out; a request's own `min_score` overrides it. |
| `idle_unload_s` | Frees the engines after this long without a request; 0 keeps them loaded. |

## Models

The graphs are exported once, on the host, from Meta's SAM 3.1 checkpoint (gated on Hugging Face:
request access at https://huggingface.co/facebook/sam3.1 and sign in with `hf auth login`). The
export needs torch and Meta's `sam3` package in a virtualenv of its own:

```bash
uv venv --python 3.12 ~/.local/share/sam3-export
VIRTUAL_ENV=~/.local/share/sam3-export uv pip install torch==2.9.0 onnx onnxruntime \
    huggingface_hub timm iopath einops pycocotools "setuptools<81" \
    "sam3 @ git+https://github.com/facebookresearch/sam3.git@2345a4ad109ac29c569da749c91d84f10dc08c40"
~/.local/share/sam3-export/bin/hf download facebook/sam3.1 sam3.1_multiplex.pt --local-dir data/models
~/.local/share/sam3-export/bin/python ros_ws/src/sam3_inference/sam3_inference/scripts/export_sam3.py \
    --checkpoint data/models/sam3.1_multiplex.pt --out data/models/sam3 --bf16 --suffix .bf16
```

The tokenizer reads [CLIP](https://github.com/openai/CLIP)'s BPE vocabulary, which ships in
`resources/`. The graphs come from [SAM 3](https://github.com/facebookresearch/sam3). The decoder
returns the 16 best instances of each phrase (`TOP_K` in `export_sam3.py`); more are dropped.

## Build requirements

CUDA 13 and TensorRT 11 (`libnvinfer-dev`, `libnvonnxparsers-dev`) from NVIDIA's apt repository,
or TensorRT 10 on JetPack 6.
Without them, as in the stack image, only the CPU parts (tokenizer, request checks) and their
tests build. TensorRT 10, as on JetPack 6, builds the graphs as strongly typed networks.

## Limits and design notes

- A CUDA error other than out of memory is sticky for the process: the node answers the request,
  then exits one second later, and `sam3_segmentation.launch.py` respawns it. Run it as its own
  process, not composed with other nodes.
- `engine_workspace_mb` and `max_cached_prompts` must be positive; the node refuses to start
  otherwise.
- The folder keeps its own CMake defaults and `.clang-format` on purpose, so it can move to a
  repository of its own.

## Running

```bash
ros2 launch sam3_inference sam3_segmentation.launch.py
ros2 service call /segment_objects sam3_inference_msgs/srv/SegmentObjects "{prompts: ['red cube']}"
```

The second call needs `image_topic` set, since it sends no image of its own.

## Tests

```bash
colcon test --packages-select sam3_inference
```

runs the tokenizer and request-check tests, which need no GPU. `check_sam3_engine` runs the
engines on one image for a manual check on a GPU:

```bash
check_sam3_engine data/models/sam3 ros_ws/src/sam3_inference/sam3_inference/resources/bpe_simple_vocab_16e6.txt.gz frame.png "ladder"
```

