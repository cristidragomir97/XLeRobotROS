# Apartment world

The default MuJoCo world is an 8 × 6 m furnished apartment with a level floor
and 2.4 m walls. A closed door fills the 1.2 m entrance in the south wall. A short central
partition leaves a 2.35 m passage at each end. The robot starts in the
northwest parking corner facing through the northern passage.

| Area | Main contents |
|---|---|
| Southwest living area | Blue sofa, 0.47 m coffee table, patterned rug, bookshelf, books, drinking glass and potted plant |
| Northeast kitchen and dining | Attributed fridge and stove, sink and counter, 0.72 m table, four chairs, pizza, pitcher and honey bottle. The counter holds a kettle and whisk |
| Southeast workshop | 0.67 m desk, pegboard, gauge box, parts tray, digital scale and spray bottle |
| Northwest parking corner | Clear floor, wall outlet, posters and a plant |

The room is defined in `src/xlerobot_sim/worlds/apartment.xml`. Prop placement
is in `src/xlerobot_sim/xlerobot_sim/apartment.py`.
The assembled `world_manifest.json` in `.runtime/lean` records the floor bounds,
closed entrance, passages, spawn and asset provenance. Fixed furniture has
simple collision geometry. Loose props have free joints and masses. The scene and
initial poses are deterministic.

Run `python3 checks/check_apartment.py --runtime /run/xlerobot` in the
development container to check the compiled floor plan, table heights,
initial contacts and loose-prop settling.

Set `XLEROBOT_WORLD=robocasa_home` in `.env` to use the earlier large home.
`room` and `empty` remain available for diagnostics. Proof captures and raw
checks live in the external archive, outside this repository.
