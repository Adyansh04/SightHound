"""The nodes' parameter defaults in code equal the values of their config files."""

import ast
from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]


def code_defaults(module: str) -> dict:
    """Return the literal defaults of a module's ``declare_parameter(name, default)`` calls."""
    tree = ast.parse((PACKAGE / 'sighthound_dataset' / f'{module}.py').read_text())
    found = {}
    for node in ast.walk(tree):
        if (
            isinstance(node, ast.Call)
            and getattr(node.func, 'attr', '') == 'declare_parameter'
            and len(node.args) == 2
            and isinstance(node.args[0], ast.Constant)
        ):
            try:
                found[node.args[0].value] = ast.literal_eval(node.args[1])
            except ValueError:
                pass  # a default that is computed, not a literal
    return found


@pytest.mark.parametrize(
    'module, node', [('remote_actions', 'remote_actions'), ('snapshot', 'snapshot')]
)
def test_code_defaults_equal_the_yaml(module: str, node: str) -> None:
    config = yaml.safe_load((PACKAGE / 'config' / f'{module}.yaml').read_text())
    values = config[node]['ros__parameters']
    defaults = code_defaults(module)
    assert defaults
    assert {k: v for k, v in defaults.items() if k in values} == {
        k: v for k, v in values.items() if k in defaults
    }
    assert set(defaults) <= set(values)
