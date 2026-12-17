"""抱箱后退的离线几何和轨迹测试，不创建 ROS 节点。"""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

import box as b


class MarkerCalibrationTests(unittest.TestCase):
    def test_marker_selection(self):
        node = Mock()
        layout = SimpleNamespace(dim=[SimpleNamespace(label=b.CAMERA_FRAME)])
        def receive(*args, **kwargs):
            data = []
            for marker_id in next(frames):
                data.extend([marker_id, 0., 1., 0., 0., 0., 1., float(marker_id)])
            node.create_subscription.call_args.args[2](SimpleNamespace(layout=layout, data=data))

        with patch.object(b, "MARKER_SAMPLE_COUNT", 2), patch.object(b.rclpy, "ok", return_value=True), \
                patch.object(b.rclpy, "spin_once", side_effect=receive):
            frames = iter([(0,), (1, 1), (1, 0)])
            marker_id, pose = b.read_marker_poses(node, (0, 1), b.MARKER_TOPIC)
            self.assertEqual((marker_id, pose.position.x), (0, 0.))
            frames = iter([(0, 1), (1,)])
            marker_id, pose = b.read_marker_poses(node, (0, 1), b.MARKER_TOPIC)
            self.assertEqual((marker_id, pose.position.x), (1, 1.))
            frames = iter([(0, 1), (0, 1)])
            self.assertEqual(b.read_marker_pose(node, 1, b.MARKER_TOPIC).position.x, 1.)

    def test_independent_marker_calibrations(self):
        rotation, center = b.box_transform_in_tag(0)
        with patch.dict(b.MARKER_CALIBRATIONS[1], MARKER_FROM_POS_M=(0.1, 0.2, 0.3), BOX_RPY_DEG=(0, 0, 90)):
            r1, c1 = b.box_transform_in_tag(1)
            expected = Rotation.from_euler("z", 90, degrees=True)
            np.testing.assert_allclose(r1.as_matrix(), expected.as_matrix())
            np.testing.assert_allclose(c1, expected.apply([0.1, 0.2, 0.3] - np.array(b.BOX_SIZE_M) / 2))
            r0, c0 = b.box_transform_in_tag(0)
            np.testing.assert_allclose(r0.as_matrix(), rotation.as_matrix())
            np.testing.assert_allclose(c0, center)


class RetreatTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock()
        self.node.tag_frame = "aruco_0"
        self.node.box_rotation_in_tag, self.node.box_center_in_tag = b.box_transform_in_tag(0)
        marker = b.make_pose([0.548, 0.002, 1.009], Rotation.from_euler("xyz", [6, -4, 3], degrees=True)
                             * b.LEVEL_ROTATION)
        pair = b.BoxNode.marker_and_box(self.node, b.pose_matrix(marker))
        self.assertTrue(b.BoxNode.apply_box(self.node, *pair, dict.fromkeys(b.GRASP_BASE_FRAMES, pair[1])))
        self.starts = {frame: b.shifted_pose(self.node.frame_poses[frame], [0, 0, b.LIFT_M])
                       for _, _, frame, _ in b.ARMS}
        self.path = b.RigidRetreat(self.starts)

    def test_each_arm_uses_its_own_calibration(self):
        identity = b.make_pose([0, 0, 0], Rotation.identity())
        self.node.forward_poses.side_effect = lambda state, links: dict.fromkeys(links, identity)
        self.node.marker_and_box.side_effect = lambda matrix: b.BoxNode.marker_and_box(self.node, matrix)
        marker = self.node.frame_poses["aruco_0"]
        transforms = {
            "left": b.pose_matrix(b.make_pose([.003, 0, 0], Rotation.from_euler("z", .012))),
            "right": b.pose_matrix(b.make_pose([0, -.004, 0], Rotation.from_euler("x", -.008))),
        }
        with patch.object(b, "load_extrinsics", side_effect=lambda arm, base: (transforms[arm], 0.)):
            poses, boxes = b.BoxNode.box_poses(self.node, marker, {b.HEAD_JOINT: 0.})
        b.BoxNode.apply_box(self.node, *poses[b.SCENE_FRAME], boxes)
        self.node.pregrasp_candidates.return_value = []
        b.BoxNode.plan_box_pick(self.node, {}, self.node.box_collision, [])
        pregrasp = self.node.pregrasp_candidates.call_args.args[1]
        for arm, (_, _, frame, side) in zip(("left", "right"), b.ARMS):
            _, box = self.node.marker_and_box(transforms[arm] @ b.pose_matrix(marker))
            expected = b.pose_matrix(box)
            expected[:3, 3] += expected[:3, :3] @ b.GRASP_OFFSETS[frame]
            np.testing.assert_allclose(b.pose_matrix(self.node.frame_poses[frame]), expected, atol=1e-12)
            expected[:3, 3] += expected[:3, 1] * side * .08
            np.testing.assert_allclose(b.pose_matrix(pregrasp[frame]), expected, atol=1e-12)

    def test_placement_distance_and_fixed_release_moves(self):
        moves = b.BoxNode.box_transfer_moves(self.node)
        self.assertEqual(moves[3][1], ((0., 0., -.037),) * 2)
        self.assertEqual(moves[4][1], ((0., .08, 0.), (0., -.08, 0.)))
        self.node.cartesian_candidates.return_value = []
        for left, right, distance in [(1.104, 1.11, .379), (1.10, 1.054, .329), (1.154, 1.154, .429)]:
            for pose, z in zip(self.starts.values(), (left, right)):
                pose.position.z = z
            b.BoxNode.plan_box_transfers(self.node, {}, self.starts, moves[2:])
            targets = self.node.cartesian_candidates.call_args.args[2]
            for frame, pose in targets.items():
                self.assertAlmostEqual(self.starts[frame].position.z - pose.position.z, distance)
            self.assertAlmostEqual(min(p.position.z for p in targets.values()), .725)
        self.node.cartesian_candidates.reset_mock()
        self.starts["l_box_grasp"].position.z = .72
        self.assertIsNone(b.BoxNode.plan_box_transfers(self.node, {}, self.starts, moves[2:]))
        self.node.cartesian_candidates.assert_not_called()

    def test_level_target_and_rigid_motion(self):
        heights = [p.position.z for p in self.starts.values()]
        self.assertGreater(abs(heights[0] - heights[1]), .01)
        for t in np.linspace(0., 1., 101):
            poses = self.path.poses(t)
            left, right = [b.pose_matrix(p) for p in poses.values()]
            expected = np.eye(4)
            expected[1, 3] = .532
            np.testing.assert_allclose(np.linalg.solve(left, right), expected, atol=1e-12)
        for pose, y in zip(poses.values(), [.266, -.266]):
            np.testing.assert_allclose(b.position_xyz(pose), [.266, y, min(heights)])
            np.testing.assert_allclose(b.pose_rotation(pose).as_matrix(),
                                       [[0, 0, 1], [0, -1, 0], [1, 0, 0]], atol=1e-12)

    def test_independent_tcp_offsets_preserved_during_retreat(self):
        # 模拟独立标定后，间距为 538 mm，且右侧具有额外的姿态和位置偏差。
        left = self.starts["l_box_grasp"]
        rotation = b.pose_rotation(left)
        axis = Rotation.from_euler("x", 1.2, degrees=True).apply([0., .538, 0.])
        right = b.make_pose(b.position_xyz(left) + rotation.apply(axis),
                            rotation * Rotation.from_euler("z", .8, degrees=True))
        starts = {"l_box_grasp": left, "r_box_grasp": right}
        path = b.RigidRetreat(starts)
        self.assertTrue(path.matches(starts, 0.))
        expected = np.linalg.solve(b.pose_matrix(left), b.pose_matrix(right))
        for t in np.linspace(0., 1., 51):
            poses = path.poses(t)
            a, c = map(b.pose_matrix, poses.values())
            np.testing.assert_allclose(np.linalg.solve(a, c), expected, atol=1e-12)
            self.assertTrue(path.matches(poses, t))
        height = min(left.position.z, right.position.z)
        np.testing.assert_allclose(a[:3, 3], [.266, .269, height], atol=1e-12)
        np.testing.assert_allclose(c[:3, 3], [.266, -.269, height], atol=1e-12)
        with self.assertRaises(ValueError):
            b.RigidRetreat(dict.fromkeys(starts, left))

    def test_relative_error_rejected(self):
        poses = self.path.poses(.5)
        for _, _, frame, side in b.ARMS:
            poses[frame].position.y += side * .0008
        self.assertFalse(self.path.matches(poses, .5))
        poses = self.path.poses(.5)
        poses["l_box_grasp"].orientation = b.make_pose(
            [0, 0, 0], b.pose_rotation(poses["l_box_grasp"]) * Rotation.from_rotvec([.01, 0, 0])
        ).orientation
        self.assertFalse(self.path.matches(poses, .5))

    def test_cached_retreat_and_descent_within_joint_tolerance(self):
        moves = b.BoxNode.box_transfer_moves(self.node)[1:3]
        start = dict.fromkeys(b.ARM_JOINTS + b.BODY_JOINTS, 0.)
        trajectory = b.RobotTrajectory()
        trajectory.joint_trajectory.joint_names = list(b.ARM_JOINTS)
        trajectory.joint_trajectory.points = [b.JointTrajectoryPoint(positions=[0.] * len(b.ARM_JOINTS))]
        self.node.retreat_candidates.return_value = [trajectory]
        self.node.cartesian_candidates.return_value = [trajectory]
        self.node.plan_box_transfers.side_effect = lambda *args: b.BoxNode.plan_box_transfers(self.node, *args)
        stages = self.node.plan_box_transfers(start, self.starts, moves)
        self.node.plan_box_transfers.reset_mock()
        measured = {k: b.shifted_pose(p, [0., 0., -.004]) for k, p in stages[0][3][1].items()}
        for index, pair in enumerate((None, measured)):
            cached = stages[index:]
            actual = {**start, b.ARM_JOINTS[0]: b.MOVEIT_START_TOLERANCE}
            result = b.BoxNode.prepare_transfer_for_execution(self.node, cached, actual, moves[index:], pair)
            self.assertIs(result, cached)
        self.node.plan_box_transfers.assert_not_called()
        self.node.tcp_poses.assert_not_called()
        for pose in stages[1][3][1].values():
            self.assertAlmostEqual(pose.position.z, b.RELEASE_Z_M)

    def test_replan_above_joint_tolerance(self):
        measured = {frame: b.shifted_pose(pose, [0., 0., -.004]) for frame, pose in self.starts.items()}
        moves = b.BoxNode.box_transfer_moves(self.node)[1:2]
        start = dict.fromkeys(b.ARM_JOINTS + b.BODY_JOINTS, 0.)
        trajectory = b.RobotTrajectory()
        trajectory.joint_trajectory.joint_names = list(b.ARM_JOINTS)
        trajectory.joint_trajectory.points = [b.JointTrajectoryPoint(positions=[0.] * len(b.ARM_JOINTS))]
        self.node.tcp_poses.return_value = measured
        self.node.read_joints.return_value = start
        self.node.retreat_candidates.return_value = [trajectory]
        self.node.plan_box_transfers.side_effect = lambda *args: b.BoxNode.plan_box_transfers(self.node, *args)
        stages = self.node.plan_box_transfers(start, self.starts, moves)
        actual = {**start, b.ARM_JOINTS[0]: .012}
        refreshed = b.BoxNode.prepare_transfer_for_execution(self.node, stages, actual, moves)
        for pose in refreshed[0][3][1].values():
            self.assertAlmostEqual(pose.position.z, min(p.position.z for p in measured.values()))

    def test_synchronized_sampling(self):
        # 用可逆的六维位姿编码代替 IK/FK 服务，验证计时、插值及逐点校验。
        def encode(link, pose):
            rotation = (b.LEVEL_ROTATION.inv() * b.pose_rotation(pose)).as_rotvec()
            names = [n for n in b.ARM_JOINTS if n[0] == link[0]]
            return dict(zip(names, np.r_[b.position_xyz(pose), rotation].tolist()))

        def decode(state):
            poses = {}
            for _, link, frame, _ in b.ARMS:
                q = [state[n] for n in b.ARM_JOINTS if n[0] == link[0]]
                poses[frame] = b.make_pose(q[:3], b.LEVEL_ROTATION * Rotation.from_rotvec(q[3:]))
            return poses

        right = self.starts["r_box_grasp"]
        self.starts["r_box_grasp"] = b.make_pose(
            b.position_xyz(right) + [.003, -.004, .001],
            b.pose_rotation(right) * Rotation.from_euler("y", .7, degrees=True))
        self.path = b.RigidRetreat(self.starts)
        start = dict.fromkeys(b.BODY_JOINTS, 0.)
        for _, link, frame, _ in b.ARMS:
            start.update(encode(link, self.starts[frame]))
        self.node._solve_ik.side_effect = lambda group, link, pose, state, **kw: {**state, **encode(link, pose)}
        self.node.tcp_poses.side_effect = decode
        self.node.call_service.return_value = SimpleNamespace(valid=True)
        for use_body in (False, True):
            trajectory = b.BoxNode.plan_rigid_retreat(self.node, start, self.path, b.ARMS, use_body)
            self.assertTrue(b.BoxNode.validate_path(self.node, trajectory, start, retreat=self.path))
            reverse = b.reverse_joint_trajectory(trajectory)
            self.assertTrue(self.path.matches(decode(b.trajectory_state(start, reverse, -1)), 0.))
            points = trajectory.joint_trajectory.points
            points[len(points) // 2].positions[-6] += .003
            self.assertFalse(b.BoxNode.validate_path(self.node, trajectory, start, retreat=self.path))


if __name__ == "__main__":
    unittest.main()
