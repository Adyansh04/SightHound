"""Converts rl_sar's B2 walking policy (TorchScript) to ONNX for the simulator's ONNX Runtime.

Python because torch's exporter is Python. Run once after scripts/fetch_robot.sh, in any Python
3.12 with torch (CPU), onnx and onnxruntime; it checks the two models agree on random inputs.

    python3 scripts/policy_to_onnx.py data/robot/policy/policy.pt data/robot/policy/policy.onnx
"""

from __future__ import annotations

import sys

import numpy as np
import onnxruntime
import torch

NUM_OBSERVATIONS = 45
NUM_ACTIONS = 12
# Largest difference allowed between TorchScript and ONNX outputs (actions are O(1)).
TOLERANCE = 1e-4


def main() -> None:
    """Export the policy and compare it with the original on random observations."""
    src, dst = sys.argv[1], sys.argv[2]
    model = torch.jit.load(src, map_location='cpu').eval()
    example = torch.zeros(1, NUM_OBSERVATIONS)
    torch.onnx.export(
        model,
        example,
        dst,
        input_names=['obs'],
        output_names=['actions'],
        dynamic_axes={'obs': {0: 'batch'}, 'actions': {0: 'batch'}},
        opset_version=17,
        dynamo=False,
    )
    session = onnxruntime.InferenceSession(dst, providers=['CPUExecutionProvider'])
    obs = np.random.default_rng(0).normal(size=(64, NUM_OBSERVATIONS)).astype(np.float32)
    with torch.inference_mode():
        expected = model(torch.from_numpy(obs)).numpy()
    actual = session.run(['actions'], {'obs': obs})[0]
    if actual.shape != (64, NUM_ACTIONS):
        raise ValueError(f'The policy returns {actual.shape}, expected (64, {NUM_ACTIONS})')
    error = float(np.max(np.abs(actual - expected)))
    if error > TOLERANCE:
        raise ValueError(f'ONNX differs from TorchScript by {error:.2e} (allowed {TOLERANCE})')
    print(
        f'Wrote {dst}: {NUM_OBSERVATIONS} observations to {NUM_ACTIONS} actions, '
        f'largest difference {error:.1e}'
    )


if __name__ == '__main__':
    main()
