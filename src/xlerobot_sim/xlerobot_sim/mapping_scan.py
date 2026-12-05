"""Simulated planar range measurements for the near field of the base."""

import math

import mujoco
import numpy as np

SCAN_FRAME = 'mapping_scan'
SCAN_TOPIC = '/mapping/scan'
SCAN_HEIGHT = .2
SCAN_RANGE = 8.
SCAN_ANGLES = np.linspace(-math.pi, math.pi, 721)


class PlanarScan:
    def __init__(self, robot):
        self.robot = robot
        model = robot.model
        # Cast against the same geometry that collides with the robot. The
        # renderer owns this model and restores its groups before drawing.
        collidable = (model.geom_contype != 0) | (model.geom_conaffinity != 0)
        self.scan_groups = np.where(collidable & ~robot.robot_geom_mask, 0, 1)
        self.render_groups = model.geom_group.copy()
        self.enabled_groups = np.array([1, 0, 0, 0, 0, 0], dtype=np.uint8)
        self.hits = np.empty(SCAN_ANGLES.size, dtype=np.int32)
        self.distances = np.empty(SCAN_ANGLES.size)

    def ranges(self):
        model, data = self.robot.model, self.robot.data
        chassis = data.xmat[self.robot.base].reshape(3, 3)
        yaw = math.atan2(chassis[1, 0], chassis[0, 0])
        angles = SCAN_ANGLES + yaw
        directions = np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
        origin = data.xpos[self.robot.base].copy()
        origin[2] += SCAN_HEIGHT - self.robot.p0[2]
        model.geom_group[:] = self.scan_groups
        try:
            mujoco.mj_multiRay(model, data, origin, directions.ravel(), self.enabled_groups,
                               True, -1, self.hits, self.distances, None, angles.size, SCAN_RANGE)
        finally:
            model.geom_group[:] = self.render_groups
        return np.where(self.distances >= 0., self.distances, np.inf)
