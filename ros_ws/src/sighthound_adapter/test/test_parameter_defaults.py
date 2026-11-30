"""The adapter's parameter defaults in code equal the values in config/adapter.yaml.

Python because it only compares the C++ source text with a YAML file.
"""

import re
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
DECLARE = re.compile(
    r'declare_parameter<(double|int|std::string)>\(\s*"([\w.]+)",\s*' r'(-?[\d.e-]+|"[^"]*")\s*\)'
)


def yaml_value(params: dict, dotted: str):
    for part in dotted.split('.'):
        params = params[part]
    return params


def test_every_scalar_default_equals_the_yaml_value():
    params = yaml.safe_load((PACKAGE / 'config' / 'adapter.yaml').read_text())['adapter'][
        'ros__parameters'
    ]
    source = (PACKAGE / 'src' / 'adapter_node.cpp').read_text()
    declared = DECLARE.findall(source)
    assert len(declared) > 30, 'the pattern no longer finds the declarations'
    for kind, name, literal in declared:
        expected = yaml_value(params, name)
        actual = literal.strip('"') if kind == 'std::string' else float(literal)
        assert actual == expected, f'{name}: code default {literal}, YAML {expected}'
