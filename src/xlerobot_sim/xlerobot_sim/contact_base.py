"""Adapt Aditya Kamath's passive-roller topology to Victor Wang's wheel frames.

Upstream sources stay pinned; only the runtime MJCF is changed. All added
geometry/mass values are simulation assumptions, not hardware measurements.
"""
from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from ament_index_python.packages import get_package_share_directory
from .base_geometry import WHEEL_BODIES

def add_contact_base(robot, config):
    share = Path(get_package_share_directory('lekiwi_mujoco'))
    source = ET.parse(share / 'mjcf/base_subtree.xml').getroot()
    templates = source.find("body[@name='left_wheel_link']").findall('body')
    defaults = ET.parse(share / 'mjcf/base_shared.xml').getroot()
    parent = robot.find('default')
    if parent is None:
        parent = ET.SubElement(robot, 'default')
    for name in ('passive_roller', 'roller_geom'):
        element = deepcopy(defaults.find(f".//default[@class='{name}']"))
        element.set('class', 'xlerobot_' + name)
        if name == 'roller_geom':
            geom = element.find('geom')
            geom.attrib.pop('material', None)
            geom.set('rgba', '0 0 0 0')
            geom.set('size', ' '.join(map(str, np.array([.009, .018, .009]) * config['wheel_radius']/.051)))
        parent.append(element)
    chassis = robot.find(".//body[@name='chassis']")
    for joint in list(chassis.findall('joint')):
        chassis.remove(joint)
    ET.SubElement(chassis, 'freejoint', name='floating_base')
    actuators = robot.find('actuator')
    for actuator in list(actuators):
        if actuator.get('name') in ('slider_actuator_x', 'slider_actuator_y', 'hinge_actuator_z'):
            actuators.remove(actuator)
    tendon = robot.find('tendon')
    if tendon is not None:
        robot.remove(tendon)
    for index, name in enumerate(WHEEL_BODIES):
        wheel = robot.find(f".//body[@name='{name}']")
        inertial = wheel.find('inertial')
        mass = float(inertial.get('mass'))
        raw = np.fromstring(inertial.get('fullinertia'), sep=' ')
        inertia = np.array([[raw[0],raw[3],raw[4]], [raw[3],raw[1],raw[5]], [raw[4],raw[5],raw[2]]])
        # Allocate 2% of the original wheel mass per roller, preserving aggregate
        # mass, COM and inertia rather than adding mass to imported CAD values.
        center = np.fromstring(inertial.get('pos'), sep=' ')
        inertia += mass * (np.dot(center, center)*np.eye(3)-np.outer(center, center))
        roller_mass = mass * .02
        radii = np.array([.009,.018,.009])*config['wheel_radius']/.051
        principal = roller_mass/5 * np.array([radii[1]**2+radii[2]**2, radii[0]**2+radii[2]**2, radii[0]**2+radii[1]**2])
        for template in templates:
            roller = deepcopy(template)
            number = template.get('name').rsplit('_',1)[1]
            roller.set('name', f'wheel{index+1}_roller_{number}')
            p = np.fromstring(template.get('pos'),sep=' ') * config['wheel_radius']/.051
            roller.set('pos', ' '.join(map(str,p)))
            joint = roller.find('joint')
            joint.set('name', f'wheel{index+1}_roller_joint_{number}')
            joint.set('class', 'xlerobot_passive_roller')
            geom = roller.find('geom')
            geom.set('name', f'wheel{index+1}_roller_collision_{number}')
            geom.set('class', 'xlerobot_roller_geom')
            geom.set('mass', str(roller_mass))
            wheel.append(roller)
            q = np.fromstring(roller.get('quat'),sep=' ')
            rotation = Rotation.from_quat(q[[1,2,3,0]]).as_matrix()
            inertia -= rotation@np.diag(principal)@rotation.T + roller_mass*(np.dot(p,p)*np.eye(3)-np.outer(p,p))
        remaining = mass - len(templates)*roller_mass
        remaining_center = mass * center/remaining
        inertia -= remaining*(np.dot(remaining_center,remaining_center)*np.eye(3)-np.outer(remaining_center,remaining_center))
        if np.linalg.eigvalsh(inertia).min() <= 0:
            raise ValueError(f'Roller allocation leaves invalid inertia in {name}')
        inertial.set('mass', str(remaining))
        inertial.set('pos', ' '.join(map(str,remaining_center)))
        inertial.set('fullinertia',' '.join(map(str,[inertia[0,0],inertia[1,1],inertia[2,2],inertia[0,1],inertia[0,2],inertia[1,2]])))
