"""Shared chassis, cart and wheel geometry for both simulated drivetrains."""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from ament_index_python.packages import get_package_share_directory
from scipy.spatial.transform import Rotation

from .cart_base import add_cart

WHEEL_BODIES = ['4-Omni-Directional-Wheel_Single_Body-v1-2',
                '4-Omni-Directional-Wheel_Single_Body-v1-1',
                '4-Omni-Directional-Wheel_Single_Body-v1']


def prepare_base_geometry(robot, config, *, passive_casters):
    chassis = robot.find(".//body[@name='chassis']")
    # Robot-world contacts only; adjacent imported convex visual meshes must not
    # collide with each other or resist the rollers' passive lateral motion.
    for geom in chassis.iter('geom'):
        if geom.get('contype') != '0':
            geom.set('contype', '2')
            geom.set('conaffinity', '1')
            geom.set('group', '3')
            # Separate visible copy from its hidden collision approximation.
            if (geom.get('type') == 'mesh' and not
                    geom.get('mesh', '').startswith(('Fixed_Jaw_part', 'Moving_Jaw_part'))):
                visual = deepcopy(geom)
                owner = next(b for b in chassis.iter('body') if geom in list(b))
                visual.set('name', owner.get('name') + '_' + (geom.get('name') or geom.get('mesh')) + '_contact_visual')
                visual.set('contype', '0')
                visual.set('conaffinity', '0')
                visual.set('group', '2')
                visual.set('mass', '0')
                owner.append(visual)
    proxy = chassis.find('geom')
    description = Path(get_package_share_directory('xlerobot_description')) / 'urdf/xlerobot.urdf'
    cart = ET.parse(description).getroot().find("link[@name='base_link']/inertial")
    origin = cart.find('origin')
    center = np.fromstring(origin.get('xyz'), sep=' ')
    rotation = Rotation.from_euler('xyz', np.fromstring(origin.get('rpy'), sep=' ')).as_matrix()
    raw = cart.find('inertia')
    xx, yy, zz, xy, xz, yz = [float(raw.get(k)) for k in ('ixx','iyy','izz','ixy','ixz','iyz')]
    inertia = rotation @ np.array([[xx,xy,xz],[xy,yy,yz],[xz,yz,zz]]) @ rotation.T
    # The canonical description owns the cart estimate and its computed inertia.
    ET.SubElement(chassis, 'inertial', mass=cart.find('mass').get('value'),
                  pos=' '.join(map(str, center)),
                  fullinertia=' '.join(map(str, [inertia[0,0],inertia[1,1],inertia[2,2],
                                                 inertia[0,1],inertia[0,2],inertia[1,2]])))
    proxy.set('pos', ' '.join(map(str, center)))
    proxy.set('mass', '0')
    proxy.set('name', 'cart_collision')
    actuators = robot.find('actuator')
    for index, name in enumerate(WHEEL_BODIES, 1):
        wheel = robot.find(f".//body[@name='{name}']")
        hub = next(b for b in chassis.iter('body') if wheel in list(b))
        joint = hub.find('joint')
        joint.set('damping', '0')
        joint.set('frictionloss', '0')
        joint.set('armature', '0.001')
        joint.set('limited', 'false')
        for geom in list(wheel.findall('geom')) + list(hub.findall('geom')):
            geom.set('contype', '0')
            geom.set('conaffinity', '0')
        actuator = actuators.find(f"velocity[@name='wheel{index}']")
        actuator.set('kv', str(config['wheel_gain']))
        actuator.set('forcerange', f"-{config['wheel_torque']} {config['wheel_torque']}")
        actuator.set('ctrlrange', f"-{config['wheel_velocity_max']} {config['wheel_velocity_max']}")
    add_cart(robot, passive_casters=passive_casters)
