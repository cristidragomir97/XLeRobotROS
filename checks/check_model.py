#!/usr/bin/env python3
"""Geometry/frame, motion, stopping, inertial and RGB-D contracts without running ROS."""
import argparse
import os
from pathlib import Path
import sys
if sys.platform != 'darwin':
    os.environ.setdefault('MUJOCO_GL', 'egl')
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/xlerobot_sim'))
from xlerobot_sim.model import Robot, prepare_scene
from xlerobot_sim.control_io import ControlExchange
from xlerobot_sim.joints import description_path, CONTROL_JOINTS
import struct
import time

from xlerobot_sim.planar_base import ACTUATORS


def transform(xyz, rpy):
    t = np.eye(4)
    t[:3, 3] = xyz
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    return t


def verify_frames(robot, description):
    model, data = robot.model, robot.data
    urdf = ET.parse(description).getroot()
    joints = urdf.findall('joint')
    rng = np.random.default_rng(23)
    for _ in range(6):
        for name, (_, address) in robot.positions.items():
            jid = model.joint(name).id
            lo, hi = model.jnt_range[jid]
            data.qpos[address] = rng.uniform(max(lo, -.5), min(hi, .5))
        for joint in joints:
            mimic = joint.find('mimic')
            if mimic is not None:
                master = model.joint(mimic.get('joint')).qposadr[0]
                slave = model.joint(joint.get('name')).qposadr[0]
                data.qpos[slave] = data.qpos[master]*float(mimic.get('multiplier','1'))+float(mimic.get('offset','0'))
        if robot.planar_drive is None:
            # Sweep a genuine floating base, including roll/pitch/height.
            base = int(model.joint('floating_base').qposadr[0])
            data.qpos[base:base+3] = model.qpos0[base:base+3] + rng.uniform(-.1, .1, 3)
            initial = Rotation.from_quat(model.qpos0[base+3:base+7][[1,2,3,0]])
            rotation = initial * Rotation.from_euler('xyz', rng.uniform(-.3,.3,3))
            data.qpos[base+3:base+7] = rotation.as_quat()[[3,0,1,2]]
        else:
            for name in ('slide_joint_x', 'slide_joint_y', 'hinge_joint_z'):
                address = int(model.joint(name).qposadr[0])
                data.qpos[address] = rng.uniform(-.3, .3)
        mujoco.mj_forward(model, data)
        p, yaw = robot.pose()
        frames = {'base_footprint': transform(p, Rotation.from_quat(robot.orientation()[[1,2,3,0]]).as_euler('xyz'))}
        pending = list(joints)
        while pending:
            ready = [j for j in pending if j.find('parent').get('link') in frames]
            assert ready, 'Disconnected URDF frame tree'
            for joint in ready:
                parent, child = joint.find('parent').get('link'), joint.find('child').get('link')
                origin = joint.find('origin')
                attrs = {} if origin is None else origin.attrib
                t = transform(np.fromstring(attrs.get('xyz','0 0 0'), sep=' '),
                              np.fromstring(attrs.get('rpy','0 0 0'), sep=' '))
                if joint.get('type') != 'fixed':
                    q = data.qpos[model.joint(joint.get('name')).qposadr[0]]
                    axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
                    motion = np.eye(4)
                    if joint.get('type') == 'prismatic':
                        motion[:3, 3] = axis*q
                    else:
                        motion[:3, :3] = Rotation.from_rotvec(axis*q).as_matrix()
                    t = t @ motion
                frames[child] = frames[parent] @ t
                pending.remove(joint)
        for b in range(1, model.nbody):
            name = model.body(b).name
            if '_roller_' in name or name.startswith('cart_caster_'):
                continue  # Internal passive physics joints do not enter the ROS tree.
            frame = frames['base_link' if name == 'chassis' else name]
            r = data.xmat[b].reshape(3, 3)
            offset = model.jnt_pos[model.body_jntadr[b]] if model.body_jntnum[b] == 1 else np.zeros(3)
            expected = np.eye(4)
            expected[:3, :3] = robot.r0.T @ r
            expected[:3, 3] = robot.r0.T @ (data.xpos[b]+r@offset-robot.p0) + [0., 0., robot.p0[2]]
            assert np.allclose(frame, expected, atol=2e-8), f'URDF/MJCF frame mismatch: {name}'
        cam = model.camera('rgbd').id
        optical = frames['head_camera_rgb_optical_frame']
        expected_rotation = robot.r0.T @ data.cam_xmat[cam].reshape(3, 3) @ np.diag([1., -1., -1.])
        assert np.allclose(optical[:3, :3], expected_rotation, atol=2e-8), 'Optical axes mismatch'
        assert np.allclose(optical[:3, 3], robot.r0.T @ (data.cam_xpos[cam]-robot.p0)+[0., 0., robot.p0[2]], atol=2e-8)
    print('PASS: full URDF/MuJoCo body and camera transforms at six nonzero poses')


def assert_stopped(robot):
    start, yaw0 = robot.pose()
    robot.step([0., 0., 0.], 110)
    end, yaw1 = robot.pose()
    linear, angular = robot.twist()
    elapsed = 110 * robot.model.opt.timestep
    assert np.linalg.norm(linear) < .02 and np.linalg.norm(angular) < .03
    assert np.linalg.norm(end - start) / elapsed < .02
    assert abs(np.mod(yaw1 - yaw0 + np.pi, 2 * np.pi) - np.pi) / elapsed < .03


def check_planar_collisions(scene):
    tree = ET.parse(scene)
    world = tree.getroot().find('worldbody')
    ET.SubElement(world, 'geom', name='stop_wall', type='box',
                  pos='0 0.80 0.45', size='.45 .05 .45')
    obstacle = ET.SubElement(world, 'body', name='push_box', pos='0 -0.75 .25')
    ET.SubElement(obstacle, 'freejoint')
    ET.SubElement(obstacle, 'geom', name='push_box', type='box', size='.13 .13 .25', mass='.6')
    collision_scene = scene.with_name('collision.xml')
    tree.write(collision_scene)
    robot = Robot(collision_scene)
    robot.step([.8, 0., 0.], 200)
    assert 0.1 < robot.twist()[0][0] <= .405
    robot.step([.25, 0., 0.], 2200)
    wall = robot.model.geom('stop_wall').id
    assert any(wall in contact.geom for contact in robot.data.contact)
    blocked, _ = robot.pose()
    assert .35 < blocked[0] < .65 and np.linalg.norm(robot.twist()[0]) < .02, blocked
    robot.step([-.25, 0., 0.], 1100)
    recovered, _ = robot.pose()
    assert blocked[0] - recovered[0] > .45
    box = robot.model.body('push_box').id
    start = robot.data.xpos[box].copy()
    robot.step([-.25, 0., 0.], 2200)
    assert robot.data.xpos[box, 1] < start[1] - .12
    robot.step([0., 0., 0.], 500)
    assert_stopped(robot)
    print('PASS: planar velocity limits, blocked motion, reverse recovery and object pushing')


def check_model(drive_model):
    expected_count = len(CONTROL_JOINTS)
    with tempfile.TemporaryDirectory(prefix='xlerobot-check-') as directory:
        description = description_path()
        path = prepare_scene(ROOT / 'dependencies/xlerobot/simulation/mujoco', directory, drive_model=drive_model)
        robot = Robot(path)
        verify_frames(robot, description)
        # Gripper visuals must use detailed source meshes, not convex collision
        # decompositions accidentally displayed as jaws.
        for mesh in ('full_Fixed_Jaw', 'full_Fixed_Jaw_Motor', 'full_Moving_Jaw'):
            assert robot.model.mesh_facenum[robot.model.mesh(mesh).id] > 1000
        for name in ('Fixed_Jaw', 'Moving_Jaw', 'Fixed_Jaw_2', 'Moving_Jaw_2'):
            body = robot.model.body(name).id
            geoms = range(robot.model.body_geomadr[body],
                          robot.model.body_geomadr[body]+robot.model.body_geomnum[body])
            visible = [g for g in geoms if robot.model.geom_group[g] == 2]
            assert len(visible) == (2 if name.startswith('Fixed') else 1)
            assert all(robot.model.geom_contype[g] == 0 and robot.model.geom_conaffinity[g] == 0 for g in visible)
        print('PASS: detailed gripper chassis/motor meshes on both arms; collision hulls hidden')
        if drive_model == 'contact':
            # Removing ground support must produce gravity-driven falling, not an
            # imposed chassis height. Wheels are the only base actuators.
            assert robot.model.joint('floating_base').type == mujoco.mjtJoint.mjJNT_FREE
            assert robot.model.nu == expected_count
            assert sum('_roller_joint_' in (robot.model.joint(i).name or '') for i in range(robot.model.njnt)) == 48
            mujoco.mj_resetData(robot.model, robot.data)
            robot.data.qpos[2] += .3
            mujoco.mj_forward(robot.model, robot.data)
            height = robot.data.xpos[robot.base,2]
            robot.step([0.,0.,0.],50)
            assert height-robot.data.xpos[robot.base,2] > .04
            robot.step([0.,0.,0.],1450)
            assert .02 < robot.data.xpos[robot.base,2] < .05
            assert robot.data.ncon > 0
            assert np.isfinite(robot.data.qpos).all()
            print('PASS: floating base falls under gravity and lands on passive roller contacts')
        else:
            assert robot.model.body_jntnum[robot.base] == 3
            joints = [robot.model.joint(name) for name in ('slide_joint_x', 'slide_joint_y', 'hinge_joint_z')]
            assert [int(joint.type[0]) for joint in joints] == [mujoco.mjtJoint.mjJNT_SLIDE] * 2 + [mujoco.mjtJoint.mjJNT_HINGE]
            assert robot.model.nu == expected_count + len(ACTUATORS)
            assert not any('_roller_joint_' in robot.model.joint(i).name for i in range(robot.model.njnt))
            check_planar_collisions(path)
        for label, command in [('forward', [.2, 0., 0.]), ('strafe', [0., .2, 0.]),
                               ('reverse', [-.2, 0., 0.]), ('rotation', [0., 0., .3]),
                               ('arc', [.2, 0., .3])]:
            mujoco.mj_resetData(robot.model, robot.data)
            mujoco.mj_forward(robot.model, robot.data)
            robot.step([0.,0.,0.],500)
            before, _ = robot.pose()
            initial_time = robot.data.time
            robot.step(command, 1000)
            assert robot.data.time - initial_time >= 1.99
            assert np.linalg.norm(before) < .02
            p, yaw = robot.pose()
            assert np.isfinite(robot.data.qpos).all()
            if label == 'forward':
                assert .3 < p[0] < .5 and abs(p[1]) < .03, (label, p)
            elif label == 'strafe':
                assert .3 < p[1] < .5 and abs(p[0]) < .03, (label, p)
            elif label == 'reverse':
                assert -.5 < p[0] < -.3 and abs(p[1]) < .04, (label, p)
            elif label == 'rotation':
                assert .5 < yaw < .7, (label, yaw)
            else:
                assert .27 < p[0] < .45 and .05 < p[1] < .22 and .5 < yaw < .7, (label, p, yaw)
            robot.step([0., 0., 0.], 500)
            assert_stopped(robot)
            print(f'PASS: {label} in ROS base axes and stopping')
        mujoco.mj_resetData(robot.model, robot.data)
        mujoco.mj_forward(robot.model, robot.data)
        robot.step([0., 0., 0.], 500)
        assert np.allclose(robot.data.sensor('imu_accel').data, [0., 0., 9.80665], atol=.05)
        assert np.linalg.norm(robot.data.sensor('imu_gyro').data) < .01
        imu_id = robot.model.body('imu_link').id
        local = robot.data.xmat[robot.base].reshape(3,3).T @ (robot.data.xpos[imu_id]-robot.data.xpos[robot.base])
        assert np.allclose(local, [0.,0.,-.015])
        if drive_model == 'contact':
            caster_contacts = {robot.model.geom(int(g)).name for contact in robot.data.contact
                               for g in contact.geom if 'cart_caster' in (robot.model.geom(int(g)).name or '')}
            assert caster_contacts == {f'cart_caster_{i}_contact' for i in range(4)}, caster_contacts
            for i in range(4):
                geom = robot.model.geom(f'cart_caster_{i}_contact').id
                lowest = robot.data.geom_xpos[geom,2]-robot.model.geom_size[geom,0]
                assert abs(lowest)<.001, (i,lowest)
            print('PASS: all four cart tyres contact the ground with passive swivel/rolling motion')
        print('PASS: bottom-base IMU location and stationary specific force')
        scene_option = mujoco.MjvOption()
        scene_option.geomgroup[3] = 0
        with mujoco.Renderer(robot.model, height=480, width=640) as renderer:
            renderer.update_scene(robot.data, camera='rgbd', scene_option=scene_option)
            rgb = renderer.render().copy()
            renderer.enable_depth_rendering()
            depth = renderer.render()
            assert rgb.shape == (480, 640, 3) and rgb.std() > 15
            assert np.isfinite(depth).all() and np.count_nonzero((depth > .15) & (depth < 8.)) > depth.size * .5
            # Metric depth must agree with a central optical ray's geometry intersection.
            cam = robot.model.camera('rgbd').id
            direction = -robot.data.cam_xmat[cam].reshape(3, 3)[:, 2].copy()
            geom = np.array([-1], dtype=np.int32)
            distance = mujoco.mj_ray(robot.model, robot.data, robot.data.cam_xpos[cam],
                                     direction, None, 1, robot.model.body('head_camera_link').id, geom)
            assert abs(float(depth[240, 320])-distance) < .03, (depth[240, 320], distance)
            print(f'PASS: textured RGB and metric depth (central wall {distance:.3f} m)')
            renderer.disable_depth_rendering()
            renderer.enable_segmentation_rendering()
            segmentation = renderer.render()
            ids = segmentation[:, :, 0]
            geometry = (segmentation[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & (ids >= 0)
            robot_pixels = geometry & robot.robot_geom_mask[np.clip(ids, 0, robot.model.ngeom-1)]
            assert not robot_pixels[240, 320], 'Self-filter must preserve central room depth'
            # The corrected mounts can place both arms outside the head camera view.
            # Exercise robot segmentation from an external view instead.
            camera = mujoco.MjvCamera()
            camera.lookat[:] = robot.data.xpos[robot.base] + [0., 0., .6]
            camera.distance, camera.azimuth, camera.elevation = 2.5, 120., -20.
            renderer.update_scene(robot.data, camera=camera, scene_option=scene_option)
            segmentation = renderer.render()
            ids = segmentation[:, :, 0]
            geometry = (segmentation[:, :, 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & (ids >= 0)
            robot_pixels = geometry & robot.robot_geom_mask[np.clip(ids, 0, robot.model.ngeom-1)]
            assert robot_pixels.sum() > 100, 'Self-filter must identify the full robot'
            print(f'PASS: self-filter identifies {robot_pixels.sum()} robot pixels without masking the wall')
        home_path = prepare_scene(ROOT / 'dependencies/xlerobot/simulation/mujoco', Path(directory)/'home', 'robocasa_home', drive_model=drive_model)
        home = Robot(home_path)
        assert len(home.joint_ids) == expected_count, 'Furniture joints must not leak into robot joint states'
        fridge = home.model.body('kitchen_fridge').id
        assert not np.any(home.robot_geom_mask[home.model.body_rootid[home.model.geom_bodyid] == fridge]), 'Self-filter masks world furniture'
        expected = {'full_raskogbody', 'full_raskogwheel1', 'full_raskogwheel2',
                    'full_topbase1', 'full_topbase2', 'full_tophead3', 'full_tophead4',
                    'full_tophead5', 'full_tophead6', 'full_XLeRobot_camera1', 'full_XLeRobot_camera2'}
        assert expected <= {home.model.mesh(i).name for i in range(home.model.nmesh)}
        assert all(home.model.geom_group[i] == 3 for i in range(home.model.ngeom)
                   if home.model.geom_bodyid[i] == home.base and home.model.geom_type[i] == mujoco.mjtGeom.mjGEOM_BOX)
        home.step([0., 0., 0.], 1000)
        assert np.isfinite(home.data.qpos).all()
        print('PASS: complete cart/head/wrist meshes, shared home, robot-only state and self-filter')
        # A controller process writes the documented ABI; only physics owns state.
        mujoco.mj_resetData(robot.model, robot.data)
        mujoco.mj_forward(robot.model, robot.data)
        exchange = ControlExchange(Path(directory) / 'control.bin', robot)
        interfaces = ET.parse(description).getroot().findall('ros2_control/joint')
        assert exchange.names == [j.get('name') for j in interfaces]
        command = np.frombuffer(exchange.memory, dtype='<f8', count=expected_count, offset=1080)
        command[:3] = robot.base_control.wheel_speeds([.12, .15, .2])
        command[3:] = [np.clip(robot.data.qpos[robot.positions[n][1]], *robot.model.actuator_ctrlrange[robot.positions[n][0]]) for n in exchange.names[3:]]
        struct.pack_into('<Q', exchange.memory, 48, 1)
        struct.pack_into('<d', exchange.memory, 40, time.monotonic())
        struct.pack_into('<Q', exchange.memory, 24, 2)
        assert np.allclose(exchange.apply(), [.12, 0., .2]), 'Public commands are differential'
        struct.pack_into('<d', exchange.memory, 40, time.monotonic()-2.)
        robot.step([.12, 0., .2], 500)
        stopped = exchange.apply()
        assert np.allclose(stopped, np.zeros(3)), 'Stale controller must stop the base'
        robot.step(stopped, 500)
        assert_stopped(robot)
        struct.pack_into('<d', exchange.memory, 40, time.monotonic()+2.)
        assert np.allclose(exchange.apply(), np.zeros(3)), 'Future-dated commands must stop the base'
        struct.pack_into('<d', exchange.memory, 40, time.monotonic())
        command[0] = np.nan
        assert np.allclose(exchange.apply(), np.zeros(3)), 'Nonfinite commands must stop the base'
        del command
        exchange.close()
        print('PASS: ROS control joint ABI, LeKiwi wheel kinematics and stale/nonfinite command stop')
        print(f'All {drive_model} model checks passed.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive-model', choices=('planar', 'contact', 'both'), default='both')
    drive_model = parser.parse_args().drive_model
    for name in ('planar', 'contact') if drive_model == 'both' else (drive_model,):
        check_model(name)
