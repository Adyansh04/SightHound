"""Each node's parameter defaults in code equal the values in its config/*.yaml.

Python because it only compares the C++ source text with YAML files.
"""

import re
from pathlib import Path

import pytest
import yaml

PACKAGE = Path(__file__).resolve().parents[1]
DECLARE = re.compile(r'declare_parameter<[^>]*(?:<[^>]*>)?[^>]*>\(\s*"([\w.]+)",\s*')


def literal(text: str):
    """Return the Python value of a C++ literal or a braced list of them."""
    text = text.strip()
    text = re.sub(r'^std::vector<[^>]*>', '', text).strip()
    if text.startswith('{'):
        return [literal(part) for part in text[1:-1].split(',') if part.strip()]
    if text in ('true', 'false'):
        return text == 'true'
    if text.startswith('"'):
        return text.strip('"')
    return float(text)


def declared_defaults(source: str) -> dict:
    found = {}
    for match in DECLARE.finditer(source):
        depth, end = 1, match.end()
        while depth:
            depth += {'(': 1, ')': -1}.get(source[end], 0)
            end += 1
        found[match.group(1)] = literal(source[match.end() : end - 1])
    return found


@pytest.mark.parametrize(
    ('source', 'config', 'node'),
    [
        (
            'odometry_publisher_node.cpp',
            'odometry_publisher.yaml',
            'odometry_publisher',
        ),
        ('lidar_front_end_node.cpp', 'lidar_front_end.yaml', 'lidar_front_end'),
    ],
)
def test_every_default_equals_the_yaml_value(source, config, node):
    params = yaml.safe_load((PACKAGE / 'config' / config).read_text())[node]['ros__parameters']
    defaults = declared_defaults((PACKAGE / 'src' / source).read_text())
    assert len(defaults) >= 8, 'the pattern no longer finds the declarations'
    for name, value in defaults.items():
        assert value == params[name], f'{name}: code default {value!r}, YAML {params[name]!r}'
    assert set(params) <= set(defaults), f'in the YAML only: {set(params) - set(defaults)}'
