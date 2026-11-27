"""The semantic layer's classes are the semantic_masks node's prompts: the two config files agree."""

from __future__ import annotations

from pathlib import Path

import yaml

SRC = Path(__file__).resolve().parents[2] / "ros_ws" / "src"


def test_the_layers_classes_are_the_prompts_in_both_costmaps() -> None:
    masks = yaml.safe_load(
        (SRC / "sighthound_perception/config/semantic_masks.yaml").read_text()
    )
    prompts = masks["semantic_masks"]["ros__parameters"]["prompts"]
    layer = yaml.safe_load(
        (SRC / "sighthound_navigation/config/nav2_semantic.yaml").read_text()
    )
    for costmap in ("local_costmap", "global_costmap"):
        params = layer[costmap][costmap]["ros__parameters"]
        semantic = params["semantic_layer"]
        for source in semantic["observation_sources"].split():
            classes = [
                c
                for t in semantic[source]["class_types"]
                for c in semantic[source][t]["classes"]
            ]
            assert sorted(classes) == sorted(prompts), (costmap, source)
