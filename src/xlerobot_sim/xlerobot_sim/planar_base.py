"""Constrained planar drivetrain using the upstream MuJoCo slide and hinge joints."""
import math
from pathlib import Path

import mujoco
import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory

ACTUATORS = ('slider_actuator_x', 'slider_actuator_y', 'hinge_actuator_z')


def add_planar_base(robot, config):
    path = Path(__file__).resolve().parents[1] / 'config/planar_base.yaml'
    if not path.is_file():
        path = Path(get_package_share_directory('xlerobot_sim')) / 'config/planar_base.yaml'
    settings = yaml.safe_load(path.read_text())
    actuators = robot.find('actuator')
    for name in ACTUATORS:
        yaw = name == ACTUATORS[2]
        gain = settings['yaw_gain' if yaw else 'linear_gain']
        force = settings['yaw_torque' if yaw else 'linear_force']
        speed = config['angular_max' if yaw else 'linear_max']
        if not all(math.isfinite(value) and value > 0 for value in (gain, force)):
            raise ValueError(f'Invalid planar actuator gain or force limit: {name}')
        actuator = actuators.find(f"velocity[@name='{name}']")
        actuator.set('kv', str(gain))
        actuator.set('forcerange', f'{-force} {force}')
        actuator.set('ctrlrange', f'{-speed} {speed}')
    # Upstream couples its planar slide and wheel joints through tendons.
    # Wheels here are independent, non-propulsive animations.
    robot.remove(robot.find('tendon'))


class PlanarDrive:
    def __init__(self, model):
        self.actuators = [model.actuator(name).id for name in ACTUATORS]
        joints = [model.joint(int(model.actuator_trnid[actuator, 0])) for actuator in self.actuators]
        self.dofs = [int(joint.dofadr[0]) for joint in joints]
        self.yaw = int(joints[2].qposadr[0])
        self.yaw_origin = model.qpos0[self.yaw]

    @classmethod
    def from_model(cls, model):
        if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, ACTUATORS[0]) < 0:
            return None
        return cls(model)

    def apply(self, data, command, wheel_control):
        # The slides precede the yaw hinge, so their axes are fixed in the
        # initial chassis frame. Rotate body-relative commands into that frame.
        heading = data.qpos[self.yaw] - self.yaw_origin
        c, s = math.cos(heading), math.sin(heading)
        vx, vy, wz = command
        data.ctrl[self.actuators] = (c * vx - s * vy, s * vx + c * vy, wz)
        dx, dy, yaw_rate = data.qvel[self.dofs]
        measured = (c * dx + s * dy, -s * dx + c * dy, yaw_rate)
        data.ctrl[wheel_control.wheels] = wheel_control.kinematics @ measured
