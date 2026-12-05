#!/usr/bin/env python3
"""Check the compiled apartment layout, support heights and loose-prop settling."""
import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runtime', type=Path, default=Path('/run/xlerobot'))
    args = parser.parse_args()
    layout = json.loads((args.runtime / 'world_manifest.json').read_text())
    if layout['world'] != 'apartment':
        parser.error('The selected runtime is not an apartment scene')
    model = mujoco.MjModel.from_binary_path(str(args.runtime / 'scene.mjb'))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    def geom(name):
        return model.geom(name).id

    floor = geom('apt_floor')
    assert np.allclose(model.geom_size[floor, :2] * 2, [8, 6])
    west, east = geom('apt_south_wall_west'), geom('apt_south_wall_east')
    entrance = (model.geom_pos[east, 0] - model.geom_size[east, 0]
                - model.geom_pos[west, 0] - model.geom_size[west, 0])
    assert math.isclose(entrance, 1.2, abs_tol=.01)
    assert layout['entrance_door'] == 'closed'
    # Test the base-height ray through the middle of the opening.
    hit = np.empty(1, dtype=np.int32)
    groups = np.array([1, 1, 0, 0, 0, 0], dtype=np.uint8)
    distance = mujoco.mj_ray(model, data, np.array([2.4, -2.5, .2]),
                             np.array([0., -1., 0.]), groups, True, -1, hit)
    assert hit[0] == geom('apt_door_leaf') and 0 < distance < .65
    partition = geom('apt_central_partition')
    assert math.isclose(3 - model.geom_size[partition, 1], 2.35, abs_tol=.01)
    for name, height in [('apt_coffee_top', .47), ('apt_dining_top', .72),
                         ('apt_desk_top', .67)]:
        ident = geom(name)
        top = data.geom_xpos[ident, 2] + model.geom_size[ident, 2]
        assert math.isclose(top, height, abs_tol=.005), (name, top)
    assert data.ncon == 0, f'Initial scene has {data.ncon} contacts'
    for _ in range(300):
        mujoco.mj_step(model, data)
    assert np.isfinite(data.qpos).all()
    loose = [item['name'] for item in layout['instances'] if item['loose']]
    asset_ids = [item['asset'] for item in layout['instances']]
    assert len(set(asset_ids)) == len(asset_ids)
    speeds = []
    for name in loose:
        body = data.body(name)
        assert -4 < body.xpos[0] < 4 and -3 < body.xpos[1] < 3 and body.xpos[2] > 0
        speeds.append(float(np.linalg.norm(body.cvel[3:])))
    assert max(speeds) < .05, f'Loose props have not settled: {max(speeds):.3f} m/s'
    print(f'PASS: 8 × 6 m apartment; closed 1.2 m entrance; 2.35 m passages; '
          f'0 initial contacts; {len(loose)} loose props settled')


if __name__ == '__main__':
    main()
