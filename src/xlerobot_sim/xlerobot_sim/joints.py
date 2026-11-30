"""The joints controlled by the XLeRobot simulator and ROS controllers."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

WHEEL_JOINTS = ['ST3215_Servo_Motor-v1-2_Hub---Servo',
                'ST3215_Servo_Motor-v1-1_Hub-2---Servo',
                'ST3215_Servo_Motor-v1_Revolute-40']
ARM_JOINTS = {side: [f'{name}_{side}' for name in
                     ('Rotation', 'Pitch', 'Elbow', 'Wrist_Pitch', 'Wrist_Roll', 'Jaw')]
              for side in ('L', 'R')}
HEAD_JOINTS = ['head_pan_joint', 'head_tilt_joint']
CONTROL_JOINTS = WHEEL_JOINTS + ARM_JOINTS['L'] + ARM_JOINTS['R'] + HEAD_JOINTS


def description_path():
    return Path(get_package_share_directory('xlerobot_description')) / 'urdf/xlerobot.urdf'
