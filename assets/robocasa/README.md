# RoboCasa-compatible Lightwheel assets

Source: https://huggingface.co/datasets/nvidia/PhysicalAI-Robotics-Manipulation-Objects-Kitchen-MJCF
Authors/attribution: NVIDIA / Lightwheel. License: CC-BY-4.0 (https://creativecommons.org/licenses/by/4.0/).

The selected appliances and tabletop props are listed in `manifest.json`.
Prepared XML scales individual props and adds computed inertials. The scene
namespaces identifiers and adapts collision masks. The manifest records the
pinned revision and SHA-256 checksums. Regenerate the prepared files with
`python3 tools/prepare_world_assets.py` in the development container. Pass
category names to regenerate only those entries.

The earlier home layout is adapted from Mr Handy's home world and lives in
src/xlerobot_sim/worlds/home.xml. The compact apartment in
src/xlerobot_sim/worlds/apartment.xml reuses its authored furniture approach and
these attributed props. Prepared assets are retained with pinned
revision/checksum metadata and baked into the Docker image.
