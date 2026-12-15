#!/usr/bin/env python3
"""Parse models/launches only; never start hardware or a flight controller."""
from pathlib import Path
import unittest
import numpy as np
import yaml
from tf.transformations import euler_matrix
import xml.etree.ElementTree as ET

from test_livox_launch import load


class ContactPointModelTest(unittest.TestCase):
    def test_separating_the_feet_preserves_the_cad_mass_properties(self):
        def base_assembly(args):
            graph = load('robots/bee/launch/bringup.launch', args)
            root = ET.fromstring(graph.params['/bee1/robot_description'].value)
            mass = 0.
            first_moment = np.zeros(3)
            tensor_at_origin = np.zeros((3, 3))
            for link in root.findall('link'):
                name = link.get('name')
                if name != 'base_link' and not name.startswith('spring_foot_'):
                    continue
                inertial = link.find('inertial')
                m = float(inertial.find('mass').get('value'))
                origin = inertial.find('origin')
                self.assertEqual(origin.get('rpy'), '0 0 0')
                c = np.fromstring(origin.get('xyz'), sep=' ')
                if name != 'base_link':
                    mount = root.find(f"joint[@name='{name}_joint']/origin")
                    self.assertEqual(mount.get('rpy'), '0 0 0')
                    c += np.fromstring(mount.get('xyz'), sep=' ')
                inertia = inertial.find('inertia')
                xx, xy, xz, yy, yz, zz = (float(inertia.get(k)) for k in
                                          ('ixx', 'ixy', 'ixz', 'iyy', 'iyz', 'izz'))
                tensor = np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
                mass += m
                first_moment += m * c
                tensor_at_origin += tensor + m * (c.dot(c) * np.eye(3) - np.outer(c, c))
            return np.r_[mass, first_moment, tensor_at_origin.ravel()]

        assembled = base_assembly([])
        split = base_assembly(['simulation:=true', 'real_machine:=false'])
        np.testing.assert_allclose(split, assembled, rtol=0, atol=1e-10)

    def test_top_pack_mount_and_body_colors(self):
        for i in (1, 2, 3):
            with self.subTest(robot_id=i):
                graph = load('robots/bee/launch/bringup.launch',
                             [f'robot_id:={i}', 'battery:=fullsend_5000_top_1300'])
                robot = ET.fromstring(graph.params[f'/bee{i}/robot_description'].value)
                self.assertIsNone(robot.find("link/visual[@name='livox_module']"))
                mount = robot.find("link[@name='top_mount']")
                trim = robot.find("link[@name='body_trim']")
                self.assertEqual(mount.find('visual/material/color').get('rgba'),
                                 trim.find('visual/material/color').get('rgba'))
                for name, mass, z in [('battery_1', 0.436, -0.023),
                                      ('top_mount', 0.009762266, 0.0685),
                                      ('battery_2', 0.220, 0.0725)]:
                    inertial = robot.find(f"link[@name='{name}']/inertial")
                    self.assertAlmostEqual(float(inertial.find('mass').get('value')), mass)
                    joint = robot.find(f"joint/child[@link='{name}']/..")
                    self.assertEqual(joint.get('type'), 'fixed')
                    self.assertEqual(joint.find('parent').get('link'), 'base_link')
                    self.assertAlmostEqual(float(joint.find('origin').get('xyz').split()[2]), z)
                rpy = robot.find("joint[@name='battery_2_joint']/origin").get('rpy')
                np.testing.assert_allclose(np.fromstring(rpy, sep=' '), [np.pi, 0, 0])

    def test_default_double_fullsend(self):
        graph = load('robots/bee/launch/bringup.launch')
        robot = ET.fromstring(graph.params['/bee1/robot_description'].value)
        self.assertIsNone(robot.find("link/visual[@name='livox_module']"))
        self.assertIsNotNone(robot.find("link[@name='top_mount']"))
        packs = [link for link in robot.findall('link') if link.get('name').startswith('battery_')]
        self.assertEqual(len(packs), 2)
        for idx, expected_z in [(1, -0.0445), (2, 0.094)]:
            link = robot.find(f"link[@name='battery_{idx}']")
            self.assertTrue(link.find('visual/geometry/mesh').get('filename').endswith('/fullsend_5000.dae'))
            self.assertEqual(float(link.find('inertial/mass').get('value')), 0.436)
            joint = robot.find(f"joint/child[@link='battery_{idx}']/..")
            self.assertEqual(joint.get('type'), 'fixed')
            self.assertEqual(joint.find('parent').get('link'), 'base_link')
            pose = joint.find('origin')
            xyz = np.fromstring(pose.get('xyz'), sep=' ')
            rotation = euler_matrix(*np.fromstring(pose.get('rpy'), sep=' '))[:3, :3]
            center = np.fromstring(link.find('inertial/origin').get('xyz'), sep=' ')
            self.assertAlmostEqual((xyz + rotation @ center)[2], expected_z)

    def test_sigp_uses_turnigy_envelope_and_mass_scaled_inertia(self):
        def pack(option, name):
            graph = load('robots/bee/launch/bringup.launch', ['battery:=' + option])
            robot = ET.fromstring(graph.params['/bee1/robot_description'].value)
            return robot.find(f"link[@name='{name}']")

        sigp = pack('fullsend_5000_top_1300', 'battery_2')
        turnigy = pack('lipo_1300x2', 'battery_1')
        for path in ('visual/geometry/mesh', 'inertial/origin'):
            self.assertEqual(sigp.find(path).attrib, turnigy.find(path).attrib)
        for axis, value in turnigy.find('inertial/inertia').attrib.items():
            expected = float(value) * 0.220 / 0.19795108
            self.assertAlmostEqual(float(sigp.find('inertial/inertia').get(axis)), expected, places=13)

    def test_battery_options_with_updated_body_inertia(self):
        # New battery-free CAD combined with the two mounted Turnigy packs.
        two_pack_com = np.array([-0.00011690607826, 0.00029512861462, -0.00778041002328])
        two_pack_inertia = np.array([[0.003779961538, -0.000062980084, -0.000013947032],
                                     [-0.000062980084, 0.003825083299, -0.000001674376],
                                     [-0.000013947032, -0.000001674376, 0.004617168627]])

        def shift(c):
            return np.dot(c, c) * np.eye(3) - np.outer(c, c)

        for args, count, pack_mass in [(['battery:=fullsend_5000'], 1, 0.436), (['battery:=none'], 0, 0),
                                       (['battery:=lipo_1300x2'], 2, 0.19795108)]:
            with self.subTest(args=args):
                graph = load('robots/bee/launch/bringup.launch', args)
                model = ET.fromstring(graph.params['/bee1/robot_description'].value)
                packs = [link for link in model.findall('link') if link.get('name').startswith('battery_')]
                self.assertEqual(len(packs), count)
                total, first, tensor = 0., np.zeros(3), np.zeros((3, 3))
                for link in [model.find("link[@name='base_link']")] + packs:
                    inertial = link.find('inertial')
                    m = float(inertial.find('mass').get('value'))
                    c = np.fromstring(inertial.find('origin').get('xyz'), sep=' ')
                    t = inertial.find('inertia')
                    I = np.array([[float(t.get('i' + ''.join(sorted((a, b)))))
                                   for b in 'xyz'] for a in 'xyz'])
                    if link in packs:
                        self.assertEqual(m, pack_mass)
                        joint = model.find(f"joint/child[@link='{link.get('name')}']/..")
                        self.assertEqual(joint.find('parent').get('link'), 'base_link')
                        origin = joint.find('origin')
                        R = euler_matrix(*map(float, origin.get('rpy').split()))[:3, :3]
                        c = np.fromstring(origin.get('xyz'), sep=' ') + R @ c
                        I = R @ I @ R.T
                    total += m
                    first += m * c
                    tensor += I + m * shift(c)
                self.assertAlmostEqual(total, 0.76622344 + count * pack_mass)
                if count == 2:
                    np.testing.assert_allclose(first / total, two_pack_com, rtol=0, atol=1e-10)
                    np.testing.assert_allclose(tensor - total * shift(two_pack_com),
                                               two_pack_inertia, rtol=0, atol=1e-10)

    def test_cad_visual_and_both_simulators_use_the_same_ball_centers(self):
        package = Path(__file__).resolve().parents[1]
        feet = yaml.safe_load((package / 'config/mujoco/mujoco_model.yaml').read_text())['bee']['compliant_feet']
        graph = load('robots/bee/launch/bringup.launch',
                     ['simulation:=true', 'real_machine:=false', 'headless:=true'])
        root = ET.fromstring(graph.params['/bee1/robot_description'].value)
        for foot in feet['feet']:
            name = foot['name']
            with self.subTest(foot=name):
                mount = root.find(f"joint[@name='spring_foot_{name}_joint']/origin")
                for v, p in zip(mount.get('xyz').split(), foot['pos']):
                    self.assertAlmostEqual(float(v), p)
                link = root.find(f"link[@name='spring_foot_{name}']")
                self.assertEqual(len(link.findall('visual')), 0)
                self.assertEqual(len(link.findall('collision')), 1)
                collision = link.find('collision')
                self.assertEqual(float(collision.find('geometry/sphere').get('radius')), feet['ball_radius'])
                offset = list(map(float, collision.find('origin').get('xyz').split()))
                self.assertEqual(offset, [0, 0, -feet['free_length']])
                visual = root.find(f"link[@name='base_link']/visual[@name='foot_ball_{name}']")
                self.assertTrue(visual.find('geometry/mesh').get('filename').endswith('/foot_ball.dae'))
                for v, p, d in zip(visual.find('origin').get('xyz').split(), foot['pos'], offset):
                    self.assertAlmostEqual(float(v), p + d)

    def test_single_vehicle_and_central_use_same_geometry(self):
        central = load('robots/bee/launch/cooperative_grasp.launch')
        offset = central.params['/bee_cooperative_grasp/controller/contact_offset'].value
        for args in [[], ['simulation:=true', 'real_machine:=false'],
                     ['simulation:=true', 'real_machine:=false', 'mujoco:=true']]:
            with self.subTest(args=args):
                c = load('robots/bee/launch/bringup.launch', ['robot_id:=2'] + args)
                self.assertFalse(any(n.type == 'bee_cooperative_grasp_node' for n in c.nodes))
                model = ET.fromstring(c.params['/bee2/robot_description'].value)
                links = model.findall("link[@name='grasp_contact_point']")
                self.assertEqual(len(links), 1)
                self.assertEqual(len(links[0]), 0)  # No mass/collision added.
                joint = model.find("joint[@name='grasp_contact_point_joint']")
                self.assertEqual(joint.attrib['type'], 'fixed')
                self.assertEqual(joint.find('parent').attrib['link'], 'fc')
                self.assertEqual(joint.find('child').attrib['link'], 'grasp_contact_point')
                self.assertEqual([float(x) for x in joint.find('origin').attrib['xyz'].split()], offset)
                self.assertEqual(joint.find('origin').attrib['rpy'], '0 0 0')
                fc = model.find("joint[@name='fc_joint']/origin")
                base_offset = [float(x) + y for x, y in zip(fc.attrib['xyz'].split(), offset)]
                for actual, expected in zip(base_offset, [0, 0, -.089]):
                    self.assertAlmostEqual(actual, expected)
                publisher = next(n for n in c.nodes if n.package == 'robot_state_publisher')
                self.assertEqual(c.params[publisher.namespace+publisher.name+'/tf_prefix'].value, 'bee2')
                # Legacy assembly point is independent of the foot reference.
                legacy = model.find("joint[@name='cp_base_joint']/origin")
                self.assertEqual([float(x) for x in legacy.attrib['xyz'].split()], [.26, 0, 0])


if __name__ == '__main__':
    unittest.main()
