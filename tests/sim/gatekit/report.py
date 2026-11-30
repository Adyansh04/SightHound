"""How a gate ends: a gate that checked nothing fails."""

from __future__ import annotations


def finish(name: str, checked: int, failed: dict[str, list[str]]) -> int:
    """Print the gate's verdict and return its exit code (0 pass, 1 fail)."""
    if checked == 0:
        failed = {**failed, name: ['nothing was checked']}
        print(f'FAIL {name}: nothing was checked', flush=True)
    print('PASS' if not failed else 'FAIL', flush=True)
    return 1 if failed else 0
