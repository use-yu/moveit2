"""抱箱后退的离线几何和轨迹测试，不创建 ROS 节点。"""
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

import box as b


class MenuBatchTests(unittest.TestCase):
    def run_menu(self, lines, node):
        from io import StringIO
        with patch.object(b, "BoxNode", return_value=node), patch.object(b, "rclpy"), \
                patch("builtins.print"), patch("sys.argv", ["box.py"]), \
                patch("sys.stdin", StringIO(lines + "\nq\n")):
            b.main()
        return [call[0] for call in node.method_calls if call[0] != "destroy_node"]

    def test_range_and_list_order(self):
        node = Mock()
        calls = self.run_menu("1-4\n8,5 ,3, 1 ,", node)
        self.assertEqual(calls, ["add_box", "pick_box", "add_table", "pick_box",
                                 "align_mobile", "add_box", "add_table", "add_box"])
        self.assertEqual([call.args[0] for call in node.add_box.call_args_list], [0., .15, 0.])
        self.assertEqual(node.pick_box.call_args.kwargs["release_z_m"], b.HIGH_RELEASE_Z_M)

    def test_mixed_ranges_and_repeats(self):
        self.assertEqual(b.parse_menu_commands("0，10 - 12, 12,14"), ["0", "10", "11", "12", "12", "14"])

    def test_fixed_body_menu(self):
        node = Mock()
        self.assertEqual(self.run_menu("15-20", node), ["forward_box"] * 6)
        self.assertEqual([c.args[0] for c in node.forward_box.call_args_list], ["15", "16", "17", "18", "19", "20"])

    def test_torso_reset_only(self):
        node = Mock()
        node.move_to_recognition.side_effect = b.BoxNode.move_to_recognition.__get__(node)
        start = {"body_joint1": .08, "body_joint2": .2}
        target = {"body_joint1": 0., "body_joint2": 0.}
        node.read_joints.side_effect = [start, target, target]
        self.run_menu("21,21", node)
        node.plan_joint_motion.assert_called_once_with(start, target, "body", b.TORSO_JOINTS)
        node.validate_path.assert_called_once()
        node.execute_trajectory.assert_called_once()
        node.head_publisher.publish.assert_not_called()
        node.add_box.assert_not_called()
        node.detect_box_poses.assert_not_called()

    def test_torso_failure_stops_batch(self):
        node = Mock()
        node.move_to_recognition.return_value = False
        self.assertEqual(self.run_menu("21,20", node), ["move_to_recognition"])
        self.assertEqual(b.parse_menu_commands("20-21"), ["20", "21"])

    def test_combined_aruco_menu(self):
        node = Mock()
        self.assertEqual(self.run_menu("21-22", node), ["move_to_recognition", "align_mobile"])
        node.align_mobile.assert_called_once_with(None, aruco=True, simultaneous=True)

    def test_backup_turn_menu(self):
        node = Mock()
        self.assertEqual(self.run_menu("23-25", node), ["backup_and_turn"] * 3)
        self.assertEqual([c.args[0] for c in node.backup_and_turn.call_args_list], ["23", "24", "25"])

    def test_table_height_menu(self):
        node = Mock()
        node.add_table.side_effect = b.BoxNode.add_table.__get__(node)
        self.run_menu("3,26-27", node)
        self.assertEqual(node.apply_scene.call_count, 3)
        for call, top in zip(node.apply_scene.call_args_list, (.76, .72, .60)):
            table, = call.args
            self.assertEqual(table.id, b.TABLE_ID)
            self.assertEqual(table.operation, b.CollisionObject.ADD)
            np.testing.assert_allclose(table.primitives[0].dimensions, [.70, 2., .07])
            np.testing.assert_allclose(b.position_xyz(table.pose), [.75, 0., top - .035])

    def test_model_pick_menu(self):
        node = Mock()
        self.assertEqual(self.run_menu("26,28", node), ["add_table", "pick_box"])
        node.add_table.assert_called_once_with(.72)
        node.pick_box.assert_called_once_with(None, use_model=True)

    def test_invalid_batch_runs_nothing(self):
        self.assertEqual(self.run_menu("1,29\n3,4-2\n8,,1\n0,q", Mock()), [])

    def test_failure_cancels_only_current_batch(self):
        node = Mock()
        node.align_mobile.return_value = False
        self.assertEqual(self.run_menu("8,5,3,1\n12", node), ["align_mobile", "add_forward_panels"])

    def test_manual_move_reads_separate_line(self):
        node = Mock()
        self.assertEqual(self.run_menu("7,3\n前 10cm", node), ["manual_move", "add_table"])
        node.manual_move.assert_called_once_with("前 10cm")
        self.assertEqual(self.run_menu("7,3\nq", Mock()), [])


class ForwardBoxTests(unittest.TestCase):
    def test_absolute_targets_and_height_adjustment(self):
        for command, start, height in (("10", .983, 1.105), ("11", .688, 1.398)):
            for delta in (-.02, 0., .03):
                with patch.object(b, "FORWARD_HEIGHT_M", .747 + delta):
                    ready, moves = b.forward_box_targets(command)
                top = height + delta
                expected = [
                    (.276, .346, start), (.276, .266, start), (.276, .266, start + .05),
                    (.276, .266, top), (.766, .266, top), (.766, .266, top - .05),
                    (.766, .346, top - .05),
                ]
                for pair, (x, y, z) in zip([ready, *[m[1] for m in moves]], expected, strict=True):
                    for frame, sign in (("l_box_grasp", 1), ("r_box_grasp", -1)):
                        np.testing.assert_allclose(b.position_xyz(pair[frame]), [x, sign*y, z])
                        np.testing.assert_allclose(b.pose_rotation(pair[frame]).as_matrix(),
                                                   b.LEVEL_ROTATION.as_matrix(), atol=1e-12)

    def test_forward_at_or_below_prelift(self):
        for command, prelift, equal_setting in (("10", 1.033, .675), ("11", .738, .087)):
            for drop in (0., .02):
                with patch.object(b, "FORWARD_HEIGHT_M", equal_setting - drop):
                    _, moves = b.forward_box_targets(command)
                    node = Mock()
                    stages = [(label, i, {}, None) for i, (label, _) in enumerate(moves)]
                    node.plan_forward_box.return_value = (None, stages)
                    node.prepare_transfer_for_execution.side_effect = lambda stages, *_: stages
                    events = []
                    node.execute_trajectory.side_effect = lambda i, *_: events.append(i) or True
                    node.wait_for_claw.side_effect = lambda value: events.append(value) or True
                    b.BoxNode.forward_box(node, command)
                expected = [(.276, prelift), (.766, prelift)]
                if drop:
                    expected.append((.766, prelift - drop))
                expected.extend([(.766, prelift - drop - .05)] * 2)
                for (_, pair), (x, z) in zip(moves[1:], expected, strict=True):
                    for pose in pair.values():
                        np.testing.assert_allclose([pose.position.x, pose.position.z], [x, z])
                release = 3 if drop else 2
                self.assertEqual(events, [0, 1, b.CLAW_CLOSED, *range(2, release + 1),
                                          b.CLAW_OPEN, release + 1, release + 2])

    def test_forward_panel_geometry(self):
        for command, height in (("10", .622), ("11", .311)):
            panels = b.forward_side_panels(command)
            self.assertEqual(len({p.id for p in panels}), 2)
            for panel, y in zip(panels, (.296, -.296), strict=True):
                self.assertEqual(panel.header.frame_id, b.SCENE_FRAME)
                self.assertEqual(panel.operation, b.CollisionObject.ADD)
                np.testing.assert_allclose(panel.primitives[0].dimensions, [.395, .05, height])
                np.testing.assert_allclose(b.position_xyz(panel.pose), [.276, y, .429 + height / 2])

    def test_panel_menu_adds_only_the_requested_obstacles(self):
        from io import StringIO
        add_panels = b.BoxNode.add_forward_panels
        with patch.object(b, "BoxNode") as cls, patch.object(b, "rclpy"), patch("builtins.print"), \
                patch("sys.argv", ["box.py"]), patch("sys.stdin", StringIO("12\n13\nq\n")):
            node = cls.return_value
            node.add_forward_panels.side_effect = add_panels.__get__(node)
            b.main()
        calls = node.apply_scene.call_args_list
        self.assertEqual(len(calls), 2)
        for call, command in zip(calls, ("10", "11")):
            self.assertEqual(list(call.args), b.forward_side_panels(command))
        node.forward_box.assert_not_called()
        node.execute_trajectory.assert_not_called()

    def test_forward_failure_tries_distinct_sampled_preparation(self):
        node = Mock()
        current = {"joint": 0.}
        ready, moves = b.forward_box_targets("20")
        active = set()
        def scene(*objects):
            self.assertEqual(len(objects), 2)
            for obj in objects:
                if obj.operation == b.CollisionObject.ADD:
                    active.add(obj.id)
                else:
                    active.remove(obj.id)
            return True
        def candidates(*args):
            for value in (1., 2., 3.):
                self.assertEqual(len(active), 2)
                yield "dual_arm", ["joint"], {"joint": value}, "test"
        def preparation(*args):
            self.assertEqual(len(active), 2)
            return b.RobotTrajectory()
        def validate(*args):
            self.assertEqual(len(active), 2)
            return True
        def transfers(*args):
            self.assertFalse(active)
            return None if node.plan_box_transfers.call_count == 1 else ["ok"]
        node.apply_scene.side_effect = scene
        node.fixed_pregrasp_candidates.return_value = [("dual_arm", ["joint"], {"joint": 1.}, "first")]
        node.pregrasp_candidates.side_effect = candidates
        node.plan_joint_motion.side_effect = preparation
        node.validate_path.side_effect = validate
        node.plan_box_transfers.side_effect = transfers
        with patch.object(b, "trajectory_state", return_value=current):
            plan = b.BoxNode.plan_forward_box(node, "20", current, ready, moves)
        self.assertEqual(plan[1], ["ok"])
        self.assertEqual([c.args[1]["joint"] for c in node.plan_joint_motion.call_args_list], [1., 2.])
        self.assertEqual(node.plan_box_transfers.call_count, 2)
        self.assertEqual(node.apply_scene.call_count, 4)
        self.assertFalse(active)

    def test_forward_failure_does_not_retry_previous_segments(self):
        node = Mock()
        ready, moves = b.forward_box_targets("20")

        def candidates(start, starts, targets, synchronized):
            self.assertTrue(synchronized)
            if targets is moves[3][1]:  # 前移失败
                return
            yield b.RobotTrajectory()
            self.fail("不应重新尝试已选定的前段轨迹")

        node.cartesian_candidates.side_effect = candidates
        with patch.object(b, "trajectory_state", return_value={}):
            self.assertIsNone(b.BoxNode.plan_box_transfers(node, {}, ready, moves))
        self.assertEqual(node.cartesian_candidates.call_count, 4)
        self.assertIn(moves[3][0], node.get_logger().error.call_args.args[0])

    def test_panel_cleanup_and_failures(self):
        ready, moves = b.forward_box_targets("11")
        for add, remove in ((False, True), (True, False), (True, True)):
            node = Mock()
            node.apply_scene.side_effect = [add, remove]
            node.pregrasp_candidates.return_value = []
            node.fixed_pregrasp_candidates.return_value = [("dual_arm", [], {}, "test")] if not remove else []
            self.assertIsNone(b.BoxNode.plan_forward_box(node, "11", {}, ready, moves))
            added, removed = node.apply_scene.call_args_list
            self.assertEqual([p.id for p in added.args], [p.id for p in removed.args])
            self.assertTrue(all(p.operation == b.CollisionObject.REMOVE for p in removed.args))
            node.plan_box_transfers.assert_not_called()

    def test_forward_sequence(self):
        for command in ("10", "11"):
            node = Mock()
            current = dict.fromkeys(b.ARM_JOINTS, 0.)
            node.read_joints.return_value = current
            node.check_pregrasp_endpoint.side_effect = [False, True]
            node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
            node._solve_ik.return_value = current
            def trajectory():
                tr = b.RobotTrajectory()
                tr.joint_trajectory.joint_names = list(current)
                tr.joint_trajectory.points = [b.JointTrajectoryPoint(positions=list(current.values()))]
                return tr
            node.plan_joint_motion.return_value = trajectory()
            node.cartesian_candidates.side_effect = lambda *args, **kwargs: [trajectory()]
            for method in ("plan_forward_box", "plan_box_transfers", "prepare_transfer_for_execution"):
                getattr(node, method).side_effect = getattr(b.BoxNode, method).__get__(node)
            events = []
            node.execute_trajectory.side_effect = lambda tr, label, start: events.append(label) or True
            node.wait_for_claw.side_effect = lambda value: events.append(value) or True
            b.BoxNode.forward_box(node, command)
            self.assertEqual([c.args[0] for c in node._solve_ik.call_args_list], ["left_arm", "right_arm"])
            for call in node._solve_ik.call_args_list:
                self.assertEqual(call.kwargs["timeout"], 0.1)
                np.testing.assert_allclose(
                    np.rad2deg([call.args[3][name] for name in b.ARM_JOINTS]),
                    [11, -27, -88, -64, -37, -136, -11, 28, 88, 65, 36, -45])
            node.pregrasp_candidates.assert_not_called()
            labels = [label for label, _ in b.forward_box_targets(command)[1]]
            self.assertEqual(events[1:], [*labels[:2], b.CLAW_CLOSED, *labels[2:4], b.CLAW_OPEN, *labels[4:]])
            self.assertEqual(node.cartesian_candidates.call_count, 6)
            for call in node.cartesian_candidates.call_args_list:
                self.assertTrue(call.kwargs["synchronized"])
            node.move_mobile_after_placement.assert_not_called()
            node.return_box.assert_not_called()

    def test_fixed_body_seed_and_matching_preset(self):
        for command, preset, height in (
            ("17", "10", .719), ("18", "11", .719),
            ("19", "10", .599), ("20", "11", .599),
            ("15", "10", .747), ("16", "11", .747),
        ):
            with self.subTest(command=command):
                ready, moves = b.forward_box_targets(command)
                with patch.object(b, "FORWARD_HEIGHT_M", height):
                    self.assertEqual((ready, moves), b.forward_box_targets(preset))
                node = Mock()
                current = {name: (i + 1) * .03 for i, name in enumerate(b.SHARED_PATH_JOINTS)}
                node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
                target = dict.fromkeys(b.SHARED_PATH_JOINTS, .05)
                node._solve_ik.side_effect = [target, target]
                with patch.object(b, "trajectory_state", return_value=target):
                    result = b.BoxNode.plan_forward_box(node, command, current, ready, moves)
                self.assertEqual(result, (node.plan_joint_motion.return_value, node.plan_box_transfers.return_value))
                self.assertEqual(list(node.apply_scene.call_args_list[0].args), b.forward_side_panels(preset))
                calls = node._solve_ik.call_args_list
                self.assertEqual([c.args[0] for c in calls], ["left_body", "right_arm"])
                left, right = [c.args[3] for c in calls]
                self.assertEqual(left["body_joint1"], 0.)
                np.testing.assert_allclose(np.rad2deg([left[n] for n in b.SHARED_PATH_JOINTS[1:]]),
                                           [-10, 89, -48, -50, -79, -12, -138, -90, 50, 47, 84, 11, -47])
                self.assertEqual(right, {**left, **{n: target[n] for n in b.SHARED_PATH_JOINTS[:-6]}})
                node.plan_joint_motion.assert_called_once_with(current, target, "dual_arm_body", b.SHARED_PATH_JOINTS)
                node.plan_box_transfers.assert_called_once_with(target, ready, moves)
                self.assertEqual(current["body_joint1"], .03)

    def test_body_only_failure_does_not_fall_back_to_pure_arms(self):
        node = Mock()
        node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
        node._solve_ik.return_value = None
        ready, moves = b.forward_box_targets("20")
        self.assertIsNone(b.BoxNode.plan_forward_box(node, "20", {}, ready, moves))
        node._solve_ik.assert_called_once()
        self.assertEqual(node._solve_ik.call_args.args[0], "left_body")
        node.plan_joint_motion.assert_not_called()
        node.plan_box_transfers.assert_not_called()

    def test_forward_body_fallback_at_matching_configuration(self):
        for command in ("10", "11"):
            node = Mock()
            ready, moves = b.forward_box_targets(command)
            current = dict.fromkeys(b.SHARED_PATH_JOINTS, .1)
            node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
            node._solve_ik.side_effect = [None, current, current]
            node.check_pregrasp_endpoint.return_value = True
            plan = b.BoxNode.plan_forward_box(node, command, current, ready, moves)
            self.assertEqual(plan, (None, node.plan_box_transfers.return_value))
            calls = node._solve_ik.call_args_list
            self.assertEqual([c.args[0] for c in calls], ["left_arm", "left_body", "right_arm"])
            self.assertEqual([c.kwargs["timeout"] for c in calls], [b.IK_TIMEOUT_SEC] * 3)
            self.assertEqual(calls[1].args[3], {**b.FORWARD_ARM_SEED, "body_joint1": 0., "body_joint2": np.pi / 6})
            node.plan_joint_motion.assert_not_called()
            node._solve_ik_candidates_from_seed.assert_not_called()

    def test_no_execution_after_plan_failure(self):
        node = Mock()
        node.read_joints.return_value = dict.fromkeys(b.SHARED_PATH_JOINTS, .1)
        node.plan_forward_box.side_effect = b.BoxNode.plan_forward_box.__get__(node)
        node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
        node._solve_ik.return_value = None
        node.pregrasp_candidates.return_value = []
        b.BoxNode.forward_box(node, "11")
        self.assertEqual(node._solve_ik.call_count, 2)
        node.pregrasp_candidates.assert_called_once()
        node.plan_box_transfers.assert_not_called()
        node.execute_trajectory.assert_not_called()
        node.wait_for_claw.assert_not_called()

    def test_pick_commands_stop_after_placement(self):
        from io import StringIO
        pick = b.BoxNode.pick_box
        with patch.object(b, "BoxNode") as cls, patch.object(b, "rclpy"), patch("builtins.print"), \
                patch("sys.argv", ["box.py"]), patch("sys.stdin", StringIO("2\n3\n4\n6\n10\n11\n14\nq\n")):
            node = cls.return_value
            node.pick_box.side_effect = pick.__get__(node)
            b.main()
        self.assertEqual([c.args[1] for c in node._pick_box.call_args_list],
                         [b.RELEASE_Z_M, b.HIGH_RELEASE_Z_M, b.RELEASE_Z_M, b.HIGH_RELEASE_Z_M])
        node.add_table.assert_called_once_with(.76)
        self.assertEqual([c.kwargs.get("fixed_seed", False) for c in node.pick_box.call_args_list],
                         [False, False, True, True])
        node.move_mobile_after_placement.assert_not_called()
        node.return_box.assert_not_called()
        self.assertEqual([c.args[0] for c in node.forward_box.call_args_list], ["10", "11"])


class BackupTurnTests(unittest.TestCase):
    def test_distance_steering_and_angle(self):
        for command, degrees in (("23", 90), ("24", -90), ("25", 180)):
            node = Mock()
            node.run_alignment_segment.side_effect = b.BoxNode.run_alignment_segment.__get__(node)
            now = 0.
            sent = []
            def wait(dt):
                nonlocal now
                now += dt
                return True
            node.spin_for.side_effect = wait
            node.mobile_speed_publisher.publish.side_effect = lambda m: sent.append((now, m))
            with patch.object(b, "monotonic", side_effect=lambda: now), patch.object(b.rclpy, "ok", return_value=True):
                self.assertTrue(b.BoxNode.backup_and_turn(node, command))
            stop = next(i for i, (_, m) in enumerate(sent) if m == b.Twist())
            self.assertEqual(sent[0][0], 0.)
            self.assertTrue(all(m.linear.x > 0 and not m.angular.z for _, m in sent[:stop]))
            self.assertAlmostEqual(sum(m.linear.x for _, m in sent[:stop])/b.MOBILE_SPEED_RATE_HZ, .35)
            t, steer = sent[stop+1]
            self.assertEqual(t, sent[stop][0])
            self.assertAlmostEqual(steer.angular.z, np.sign(degrees)*.001)
            self.assertAlmostEqual(sent[stop+2][0] - t, 2.5)
            turn_stop = next(i for i in range(stop+2, len(sent)) if sent[i][1] == b.Twist())
            turn = sent[stop+2:turn_stop]
            self.assertTrue(all(m.linear == b.Vector3() for _, m in turn))
            self.assertAlmostEqual(sum(m.angular.z for _, m in turn)/b.MOBILE_SPEED_RATE_HZ, np.deg2rad(degrees))
            self.assertEqual(sent[-1][1], b.Twist())
            if command == "25":
                t, steer = sent[turn_stop+1]
                self.assertEqual(t, sent[turn_stop][0])
                self.assertAlmostEqual(steer.linear.y, .001)
                right = sent[turn_stop+2:-1]
                self.assertAlmostEqual(right[0][0] - t, 2.5)
                self.assertTrue(all(m.linear.y > 0 and not m.linear.x and not m.angular.z for _, m in right))
                self.assertAlmostEqual(sum(m.linear.y for _, m in right)/b.MOBILE_SPEED_RATE_HZ, .60)
            else:
                self.assertEqual(turn_stop, len(sent)-1)

    def test_failed_turn_skips_right_move(self):
        node = Mock()
        node.run_alignment_segment.side_effect = [True, False]
        self.assertFalse(b.BoxNode.backup_and_turn(node, "25"))
        self.assertEqual([c.args[0] for c in node.run_alignment_segment.call_args_list], ["x", "yaw"])

    def test_abort_before_turn(self):
        node = Mock()
        self.assertFalse(b.BoxNode.backup_and_turn(node, "23", lambda _: False))
        node.run_alignment_segment.assert_not_called()
        node.run_alignment_segment.return_value = False
        self.assertFalse(b.BoxNode.backup_and_turn(node, "23"))
        node.run_alignment_segment.assert_called_once()


class AlignmentTests(unittest.TestCase):
    def alignment_node(self, marker_id=0):
        node = Mock(marker_id=marker_id, sim=False)
        node.read_head_position.return_value = .285
        node.read_alignment_marker.side_effect = b.BoxNode.read_alignment_marker.__get__(node)
        return node

    def test_head_arrives_before_alignment_observation(self):
        for aruco in (False, True):
            node = self.alignment_node()
            node.read_head_position.side_effect = [.785, .285]
            rotation = Rotation.from_euler("z", -np.pi/2) if aruco else Rotation.from_euler("x", np.pi)
            marker = b.make_pose([.6, 0., .8], rotation)
            def observe(*args):
                node.head_publisher.publish.assert_called_once_with(b.Float32(data=.285))
                self.assertEqual([c.args for c in node.read_head_position.call_args_list], [(), (.285,)])
                return (22 if aruco else 0), marker
            node.read_alignment_marker.side_effect = observe
            self.assertTrue(b.BoxNode.align_mobile(node, aruco=aruco))
            self.assertEqual(node.read_alignment_marker.call_count, 3)

    def test_alignment_head_failure_or_cancel_stops_before_vision(self):
        for readings, accepted, sends in (([None], True, 0), ([.785, None], True, 1), ([.785], False, 0)):
            node = self.alignment_node()
            node.read_head_position.side_effect = readings
            self.assertFalse(b.BoxNode.align_mobile(node, lambda _: accepted))
            self.assertEqual(node.head_publisher.publish.call_count, sends)
            node.read_alignment_marker.assert_not_called()
            node.run_alignment_segment.assert_not_called()

    def test_current_base_coordinates(self):
        for angle in (-0.5, 0., 0.3):
            yaw = Rotation.from_euler("z", angle)
            marker = b.make_pose([.62, -.12, .8], yaw * Rotation.from_euler("x", 170, degrees=True))
            np.testing.assert_allclose(b.alignment_offsets(marker), [angle, -.12, .02], atol=1e-12)
        with self.assertRaises(ValueError):
            b.alignment_offsets(b.make_pose([.5, 0., .8], Rotation.from_euler("x", 90, degrees=True)))

    def test_aruco_alignment(self):
        node = self.alignment_node()
        node.marker_transforms.side_effect = lambda *args: b.BoxNode.marker_transforms(node, *args)
        node.read_joints.return_value = {b.HEAD_JOINT: 0.}
        identity = b.make_pose([0, 0, 0], Rotation.identity())
        node.forward_poses.side_effect = lambda state, links: dict.fromkeys(links, identity)
        camera = b.pose_matrix(b.make_pose([.1, 0., .2], Rotation.identity()))
        yaw = Rotation.from_euler("z", -.3)
        position = yaw.apply([.51, -.12, .8]) - camera[:3, 3]
        marker = b.make_pose(position, yaw * Rotation.from_euler("z", -np.pi/2))
        second = b.make_pose([.56, -.12, .6], Rotation.from_euler("z", -np.pi/2 + .08))
        third = b.make_pose([.41, .01, .6], Rotation.from_euler("z", -np.pi/2 - .04))
        frames = [{22: identity, 23: marker}, {23: second}, {23: third}]
        with patch.object(b, "read_marker_poses", side_effect=frames) as detect, \
                patch.object(b, "load_extrinsics", return_value=(camera, 0.)):
            self.assertTrue(b.BoxNode.align_mobile(node, aruco=True))
        self.assertEqual([c.args for c in detect.call_args_list],
                         [(node, ids, "/aruco_poses") for ids in ((22, 23), (23,), (23,))])
        self.assertEqual(node.read_joints.call_count, 3)
        node.read_head_position.assert_called_once_with()
        node.head_publisher.publish.assert_not_called()
        node.select_marker.assert_not_called()
        calls = node.run_alignment_segment.call_args_list
        self.assertEqual([c.args[0] for c in calls], ["yaw", "y", "x"])
        np.testing.assert_allclose([sum(c.args[1])/b.MOBILE_SPEED_RATE_HZ for c in calls], [-.3, -.12, -.09])

    def test_combined_aruco_endpoint_and_timing(self):
        for angle in (-.7, 0., .35, 1.5):
            node = Mock(sim=False)
            marker = b.make_pose([.85, -.16, .8], Rotation.from_euler("z", angle - np.pi/2))
            node.read_alignment_marker.return_value = (23, marker)
            node.run_alignment_segment.side_effect = b.BoxNode.run_alignment_segment.__get__(node)
            sent = []
            now = 0.
            def wait(dt):
                nonlocal now
                now += dt
                return True
            node.spin_for.side_effect = wait
            node.mobile_speed_publisher.publish.side_effect = lambda msg: sent.append((now, msg))
            with patch.object(b, "monotonic", side_effect=lambda: now), patch.object(b.rclpy, "ok", return_value=True):
                self.assertTrue(b.BoxNode.align_mobile(node, aruco=True, simultaneous=True))
            node.read_alignment_marker.assert_called_once_with(True, None)
            node.read_head_position.assert_not_called()
            node.run_alignment_segment.assert_called_once()
            self.assertEqual(sent[-1][1], b.Twist())
            np.testing.assert_allclose([t for t, _ in sent], np.arange(len(sent))/b.MOBILE_SPEED_RATE_HZ)
            # 按车身速度积分，验证最终标签在车身正前方，且横向和角度误差为零。
            position, heading = 0j, 0.
            for (t, msg), (end, _) in zip(sent, sent[1:]):
                velocity = -complex(msg.linear.x, msg.linear.y)
                self.assertLessEqual(abs(velocity), b.ALIGN_SPEED_MPS + 1e-10)
                self.assertLessEqual(abs(msg.angular.z), b.ALIGN_YAW_RADPS + 1e-10)
                if angle:
                    self.assertTrue(msg.linear.x and msg.linear.y and msg.angular.z)
                turn = msg.angular.z * (end - t)
                position += velocity * np.exp(1j * (heading + turn/2)) * np.sinc(turn/(2*np.pi)) * (end - t)
                heading += turn
            self.assertAlmostEqual(heading, angle)
            self.assertAlmostEqual((.85 - .16j - position) * np.exp(-1j * heading), .60)

    def test_combined_aruco_no_motion_or_cancel(self):
        node = Mock()
        for x in (.6, .8):
            marker = b.make_pose([x, 0., .8], Rotation.from_euler("z", -np.pi/2))
            node.read_alignment_marker.return_value = (22, marker)
            self.assertEqual(b.BoxNode.align_mobile(node, lambda _: False, aruco=True, simultaneous=True), x == .6)
        node.run_alignment_segment.assert_not_called()

    def test_aruco_missing_or_vertical_axis(self):
        node = self.alignment_node()
        with patch.object(b, "read_marker_poses", return_value={}):
            self.assertFalse(b.BoxNode.align_mobile(node, aruco=True))
        node.run_alignment_segment.assert_not_called()
        with self.assertRaises(ValueError):
            b.alignment_offsets(b.make_pose([.5, 0., .8], Rotation.from_euler("y", np.pi/2)), aruco=True)

    def test_profile_integral_and_limits(self):
        for distance in (0., .00001, -.009, .02, .23, -.82):
            v = b.alignment_profile(distance, .03, .50, 1.)
            self.assertAlmostEqual(sum(v) / b.MOBILE_SPEED_RATE_HZ, distance)
            self.assertEqual(v, v[::-1])
            samples = np.array([0., 0., *v, 0., 0.])
            self.assertLessEqual(max(abs(samples)), .03 + 1e-10)
            self.assertLessEqual(max(abs(np.diff(samples))) * b.MOBILE_SPEED_RATE_HZ, .50)
            self.assertLessEqual(max(abs(np.diff(samples, 2))) * b.MOBILE_SPEED_RATE_HZ**2, 1.)

    def test_timed_commands(self):
        node = self.alignment_node(1)
        yaw = Rotation.from_euler("z", .3)
        marker = b.make_pose(yaw.apply([.51, -.12, .8]), yaw * Rotation.from_euler("x", np.pi))
        second = b.make_pose([.67, -.12, .8], Rotation.from_euler("x", np.pi))
        third = b.make_pose([.51, .03, .8], Rotation.from_euler("x", np.pi))
        node.detect_box_poses.side_effect = [
            ({b.SCENE_FRAME: (pose, None)}, {}, {}) for pose in (marker, second, third)
        ]
        node.run_alignment_segment.side_effect = lambda *args: b.BoxNode.run_alignment_segment(node, *args)
        now = 0.
        sent = []
        def wait(dt):
            nonlocal now
            now += dt
            return True
        node.spin_for.side_effect = wait
        node.mobile_speed_publisher.publish.side_effect = lambda m: sent.append(
            (now, np.array([m.angular.z, m.linear.y, m.linear.x])))
        with patch.object(b, "monotonic", side_effect=lambda: now), patch.object(b.rclpy, "ok", return_value=True):
            self.assertTrue(b.BoxNode.align_mobile(node))
        self.assertEqual([c.kwargs["target_id"] for c in node.detect_box_poses.call_args_list], [None, 1, 1])
        for index, distance in enumerate([.3, .12, .09]):
            start, steer = sent.pop(0)
            self.assertAlmostEqual(steer[index], np.sign(distance) * .001)
            self.assertAlmostEqual(sent[0][0] - start, 2.5)
            total = np.zeros(3)
            while sent[0][1].any():
                t, velocity = sent.pop(0)
                total += velocity * (sent[0][0] - t)
            sent.pop(0)
            np.testing.assert_allclose(total, np.eye(3)[index] * distance, atol=1e-10)
        self.assertFalse(sent)

    def test_observations_interleaved_and_stop_on_loss(self):
        marker = b.make_pose([.65, .12, .8], Rotation.from_euler("z", .2) * Rotation.from_euler("x", np.pi))
        for count in (1, 2, 3):
            node = self.alignment_node()
            events = []
            def observe(aruco, target_id):
                events.append("read")
                return (1, marker) if events.count("read") <= count else None
            node.read_alignment_marker.side_effect = observe
            node.run_alignment_segment.side_effect = lambda axis, values: events.append(axis) or True
            confirm = Mock(return_value=True)
            self.assertEqual(b.BoxNode.align_mobile(node, confirm), count == 3)
            self.assertEqual(events, ["read", "yaw", "read", "y", "read", "x"][:count*2+1])
            confirm.assert_called_once()

    def test_far_alignment_uses_new_measurements_for_one_extra_pass(self):
        for aruco in (False, True):
            node = Mock()
            tag = 22 if aruco else 0
            base = Rotation.from_euler("z", -np.pi/2) if aruco else Rotation.from_euler("x", np.pi)
            observations = [(1.4, 0., .2), (1.5, -.1, 0.), (2.1, 0., 0.),
                            (1.6, 0., -.05), (1.58, .04, 0.), (1.62, 0., 0.)]
            node.read_alignment_marker.side_effect = [
                (tag, b.make_pose([x, y, .8], Rotation.from_euler("z", angle) * base))
                for x, y, angle in observations
            ]
            confirm = Mock(return_value=True)
            self.assertTrue(b.BoxNode.align_mobile(node, confirm, aruco=aruco))
            confirm.assert_called_once()
            self.assertEqual([c.args for c in node.read_alignment_marker.call_args_list],
                             [(aruco, None)] + [(aruco, tag)] * 5)
            calls = node.run_alignment_segment.call_args_list
            self.assertEqual([c.args[0] for c in calls], ["yaw", "y", "x"] * 2)
            np.testing.assert_allclose([sum(c.args[1])/b.MOBILE_SPEED_RATE_HZ for c in calls],
                                       [.2, -.1, .5, -.05, .04, 1.02])

    def test_alignment_threshold_and_lost_marker_after_approach(self):
        for x in (1.6, 2.0):
            node = Mock()
            node.read_alignment_marker.side_effect = [
                (0, b.make_pose([distance, 0., .8], Rotation.from_euler("x", np.pi)))
                for distance in (2.2, 2.1, x)
            ] + [None]
            self.assertEqual(b.BoxNode.align_mobile(node), x == 1.6)
            node.run_alignment_segment.assert_called_once()
            axis, values = node.run_alignment_segment.call_args.args
            self.assertEqual(axis, "x")
            self.assertAlmostEqual(sum(values)/b.MOBILE_SPEED_RATE_HZ, 1.0 if x == 1.6 else .4)

    def test_zero_yaw_and_y_still_refresh_x(self):
        node = self.alignment_node()
        node.read_alignment_marker.side_effect = [
            (0, b.make_pose([x, y, .8], Rotation.from_euler("x", np.pi)))
            for x, y in ((.7, .1), (.6, 0.), (.4, 0.))
        ]
        self.assertTrue(b.BoxNode.align_mobile(node))
        node.run_alignment_segment.assert_called_once()
        axis, values = node.run_alignment_segment.call_args.args
        self.assertEqual(axis, "x")
        self.assertAlmostEqual(sum(values) / b.MOBILE_SPEED_RATE_HZ, -.20)

    def test_no_x_motion_at_target_distance(self):
        node = self.alignment_node()
        node.read_alignment_marker.side_effect = [
            (0, b.make_pose([x, 0., .8], Rotation.from_euler("x", np.pi)))
            for x in (.72, .65, .60)
        ]
        self.assertTrue(b.BoxNode.align_mobile(node))
        self.assertEqual(node.read_alignment_marker.call_count, 3)
        node.run_alignment_segment.assert_not_called()

    def test_cancel_or_lost_vision(self):
        node = self.alignment_node()
        marker = b.make_pose([.55, .1, .9], Rotation.from_euler("x", np.pi))
        for result in (None, ({b.SCENE_FRAME: (marker, None)}, {}, {})):
            node.detect_box_poses.return_value = result
            self.assertFalse(b.BoxNode.align_mobile(node, lambda prompt: False))
        node.mobile_speed_publisher.publish.assert_not_called()
        node.run_alignment_segment.assert_not_called()


class ManualMoveTests(unittest.TestCase):
    def test_direction_units(self):
        for command, expected in (
            ("前进 10cm", {"x": .1}), ("后 0.1", {"x": -.1}),
            ("左移10厘米", {"y": .1}), ("右 .1m", {"y": -.1}),
            ("逆时针 90°", {"angle": 90}), ("顺时针 90", {"angle": -90}),
        ):
            self.assertEqual(b.manual_move_payload(command), expected)
        for invalid in ("前 -1", "左 0", "后 nan", "右转 2m", "左 30度", "前 1 左 2"):
            with self.assertRaises(ValueError):
                b.manual_move_payload(invalid)

    def test_wait_for_terminal_result(self):
        for status, label in (("succeeded", "执行成功"), ("failed", "失败或取消"), ("finished", "执行结束")):
            node = Mock()
            replies = iter(['{"status":"running"}', '{"status":1}', '{"status":"' + status + '"}'])

            def receive(node, timeout_sec):
                b.BoxNode.on_manual_move_result(node, b.String(data=next(replies)))

            with patch.object(b.rclpy, "ok", return_value=True), patch.object(b.rclpy, "spin_once", receive):
                b.BoxNode.manual_move(node, "右 10cm")
            node.manual_move_publisher.publish.assert_called_once_with(b.String(data='{"y": -0.1}'))
            log = node.get_logger()
            self.assertIn(label, (log.error if status == "failed" else log.info).call_args.args[0])
            self.assertIsNone(node.manual_move_results)

    def test_timeout_does_not_resend(self):
        node = Mock()
        with patch.object(b.rclpy, "ok", return_value=True), patch.object(b, "MANUAL_MOVE_TIMEOUT_SEC", 0):
            b.BoxNode.manual_move(node, "前 0.1")
        node.manual_move_publisher.publish.assert_called_once()
        self.assertIn("未确认", node.get_logger().warning.call_args.args[0])


class FixedSeedTests(unittest.TestCase):
    def test_ten_failed_rounds_keep_timeout_and_order(self):
        node = Mock(fixed_seed=True)
        node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
        node._solve_ik.return_value = None
        poses = {frame: object() for _, _, frame, _ in b.ARMS}
        self.assertEqual(list(b.BoxNode.pregrasp_candidates(node, {}, poses)), [])
        calls = node._solve_ik.call_args_list
        self.assertEqual([c.args[0] for c in calls], ["left_arm", "left_body"] * 10)
        self.assertTrue(all(c.kwargs["timeout"] == b.IK_TIMEOUT_SEC for c in calls))

    def test_retry_stops_when_next_candidate_is_accepted(self):
        node = Mock(fixed_seed=True)
        node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
        poses = {frame: object() for _, _, frame, _ in b.ARMS}
        node._solve_ik.side_effect = [None, None, b.FIXED_ARM_SEED, b.FIXED_ARM_SEED]
        candidates = b.BoxNode.pregrasp_candidates(node, {}, poses)
        self.assertEqual(next(candidates)[0], "dual_arm")
        candidates.close()
        self.assertEqual(node.fixed_pregrasp_candidates.call_count, 2)
        self.assertEqual(node._solve_ik.call_count, 4)

    def test_seeds_and_body_following(self):
        node = Mock(fixed_seed=True)
        node.fixed_pregrasp_candidates.side_effect = lambda *args: b.BoxNode.fixed_pregrasp_candidates(node, *args)
        current = dict.fromkeys(b.SHARED_PATH_JOINTS, .15)
        poses = {frame: object() for _, _, frame, _ in b.ARMS}
        left = dict.fromkeys(b.ARM_JOINTS[:6], .3)
        right = dict.fromkeys(b.ARM_JOINTS[6:], -.4)
        body = dict(body_joint1=.07, body_joint2=-.1)
        node._solve_ik.side_effect = [left, right, {**left, **body}, right]
        candidates = b.BoxNode.pregrasp_candidates(node, current, poses)
        self.assertEqual(next(candidates)[:3], ("dual_arm", b.ARM_JOINTS, {**left, **right}))
        self.assertEqual(node._solve_ik.call_count, 2)
        self.assertEqual(next(candidates)[:3], ("dual_arm_body", b.SHARED_PATH_JOINTS, {**body, **left, **right}))
        candidates.close()
        node._solve_ik_candidates_from_seed.assert_not_called()
        calls = node._solve_ik.call_args_list
        self.assertEqual([c.args[0] for c in calls], ["left_arm", "right_arm", "left_body", "right_arm"])
        self.assertEqual([c.kwargs["timeout"] for c in calls], [b.IK_TIMEOUT_SEC] * 4)
        seeds = [c.args[3] for c in calls]
        for seed in seeds[:3]:
            np.testing.assert_allclose(np.rad2deg([seed[n] for n in b.ARM_JOINTS]),
                                       [4, -22, -85, -68, -42, -140, 0, 35, 81, 69, 46, 42])
        for seed in seeds[:2]:
            self.assertEqual([seed[n] for n in b.TORSO_JOINTS], [.15, .15])
        self.assertEqual(tuple(seeds[2][n] for n in b.TORSO_JOINTS), b.FIXED_SEED[:2])
        self.assertEqual(seeds[3], {**seeds[2], **left, **body})

    def test_no_right_lead(self):
        for fixed in (False, True):
            for height in (b.RELEASE_Z_M, b.HIGH_RELEASE_Z_M):
                with self.subTest(fixed=fixed, height=height):
                    node = Mock()
                    node.plan_cartesian.return_value = node.plan_shared_body_line.return_value = None
                    node.plan_rigid_retreat.return_value = None

                    def plan(confirm, release):
                        self.assertEqual(node.fixed_seed, fixed)
                        self.assertEqual(release, height)
                        list(b.BoxNode.cartesian_candidates(node, {}, {}, {}))
                        list(b.BoxNode.retreat_candidates(node, {}, None))
                        return None

                    node._pick_box.side_effect = plan
                    b.BoxNode.pick_box(node, release_z_m=height, fixed_seed=fixed)
                    node.plan_shared_body_line.assert_called_once_with(
                        {}, {}, {}, *b.ARMS, speed_scale=b.ARM_SPEED_SCALE)
                    self.assertEqual([c.args[2:] for c in node.plan_rigid_retreat.call_args_list],
                                     [(b.ARMS, False), (b.ARMS, True)])
                    # 批量指令切换到向前搬箱后，仍只尝试纯双臂和左臂主导。
                    node.plan_cartesian.reset_mock()
                    node.plan_shared_body_line.reset_mock()
                    ready, moves = b.forward_box_targets("20")
                    targets = moves[0][1]
                    list(b.BoxNode.cartesian_candidates(node, {}, ready, targets, synchronized=True))
                    node.plan_cartesian.assert_called_once()
                    node.plan_shared_body_line.assert_called_once_with(
                        {}, ready, targets, *b.ARMS, speed_scale=b.ARM_SPEED_SCALE)

    def test_failure_reports_duration_and_resets_mode(self):
        node = Mock()
        node._pick_box.side_effect = lambda *args: b.BoxNode._pick_box(node, *args)
        node.box_transfer_moves.return_value = b.pick_transfer_moves(.8, b.RELEASE_Z_M)
        node.plan_box_pick.return_value = None
        with patch.object(b, "monotonic", side_effect=[1., 2.25]), patch("builtins.print") as output:
            b.BoxNode.pick_box(node, fixed_seed=True)
        output.assert_called_once_with("抱箱规划失败，总求解时间 1.250 s", flush=True)
        self.assertFalse(node.fixed_seed)
        node.command_claw.assert_not_called()
        node.execute_trajectory.assert_not_called()


class ExecutionLogTests(unittest.TestCase):
    def test_execution_time_and_joint_motion(self):
        tr = b.RobotTrajectory()
        tr.joint_trajectory.joint_names = ["body_joint1", "body_joint2", "l_arm_joint1"]
        for i, x in enumerate((0., .1, 0.)):
            tr.joint_trajectory.points.append(b.JointTrajectoryPoint(
                positions=[x, .2, i * .1], time_from_start=b.Duration(sec=i)))
        for success in (True, False):
            node = Mock()
            node.run_trajectory_action.return_value = success
            with patch.object(b, "monotonic", side_effect=[10., 12.125]):
                self.assertEqual(b.BoxNode.execute_trajectory(node, tr, "后退", {}), success)
            node.run_trajectory_action.assert_called_once_with(tr, 2.)
            begin, end = [call.args[0] for call in node.get_logger().info.call_args_list]
            self.assertIn("运动关节 body_joint1, l_arm_joint1，保持关节 body_joint2", begin)
            self.assertIn("计划时长 2.000 s，执行耗时 2.125 s", end)
            self.assertIn("[完成]" if success else "[未完成]", end)
            self.assertEqual(node.log_arrival_error.called, success)

    def test_claw_wait_time(self):
        node = Mock()
        node.spin_for.return_value = True
        with patch.object(b, "monotonic", side_effect=[3., 4.01]):
            self.assertTrue(b.BoxNode.wait_for_claw(node, b.CLAW_CLOSED))
        node.command_claw.assert_called_once_with(b.CLAW_CLOSED)
        node.spin_for.assert_called_once_with(b.CLAW_SETTLE_SEC)
        self.assertIn("等待耗时 1.010 s", node.get_logger().info.call_args.args[0])


class RecognitionTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock(sim=False, marker_ids=(0, 1))
        self.node.detect_box_poses.side_effect = lambda: b.BoxNode.detect_box_poses(self.node)
        self.node.move_to_recognition.side_effect = lambda *args: b.BoxNode.move_to_recognition(self.node, *args)
        self.start = {"body_joint1": .08, "body_joint2": .2}

    @patch.object(b, "SIM_MARKER_XYZ_M", (.06834, .030735, .603691))
    def test_sim_uses_tag_one_in_camera_frame(self):
        node = self.node
        node.sim = True
        node.read_joints.return_value = {"body_joint1": 0., "body_joint2": 0., b.HEAD_JOINT: .1}
        node.box_poses.return_value = None
        with patch.object(b, "read_marker_poses") as detect:
            b.BoxNode.add_box(node)
            detect.assert_not_called()
        detections, joints = node.box_poses.call_args.args
        self.assertEqual(joints, node.read_joints.return_value)
        self.assertEqual(list(detections), [1])
        np.testing.assert_allclose(b.position_xyz(detections[1]), [.06834, .030735, .603691])
        np.testing.assert_allclose(b.pose_rotation(detections[1]).as_rotvec(), [.656389, .670438, -1.472261])

    def test_recognition_after_body_arrival(self):
        for command, lift in (("1", 0.), ("5", .15)):
            with self.subTest(command=command), patch.object(b, "read_marker_poses", return_value={}) as detect:
                node = self.node
                node.reset_mock()
                node.read_head_position.side_effect = [0.1, 0.785]
                target = {"body_joint1": lift, "body_joint2": 0.}
                node.read_joints.side_effect = [self.start, target]
                def sample(*args):
                    node.execute_trajectory.assert_called_once()
                    node.read_head_position.assert_called_with(0.785)
                    self.assertEqual(node.read_joints.call_count, 2)
                    return {}
                detect.side_effect = sample
                b.BoxNode.add_box(node, b.RECOGNITION_LIFT_M[command], head_target=b.RECOGNITION_HEAD_RAD)
                node.head_publisher.publish.assert_called_once_with(b.Float32(data=0.785))
                node.plan_joint_motion.assert_called_once_with(self.start, target, "body", b.TORSO_JOINTS)
                node.validate_path.assert_called_once()
                detect.assert_called_once()

    def test_head_command_before_body_and_feedback_before_detection(self):
        node = self.node
        target = 0.785
        node.read_joints.side_effect = [self.start, {"body_joint1": 0., "body_joint2": 0.}]
        node.read_head_position.side_effect = b.BoxNode.read_head_position.__get__(node)
        feedback = iter([0.1, 0.4, target])

        def tick(node, timeout_sec):
            if node.create_subscription.call_count == 1:
                node.head_publisher.publish.assert_not_called()
            else:
                node.execute_trajectory.assert_called_once()
            node.detect_box_poses.assert_not_called()
            args = node.create_subscription.call_args.args
            self.assertEqual(args[1], "/driver_report/camera_motor_info")
            args[2](SimpleNamespace(position=next(feedback)))

        def plan(*args):
            node.head_publisher.publish.assert_called_once_with(b.Float32(data=target))
            return Mock()

        node.plan_joint_motion.side_effect = plan
        confirm = Mock(return_value=True)
        with patch.object(b.rclpy, "ok", return_value=True), patch.object(b.rclpy, "spin_once", side_effect=tick) as spin, \
                patch.object(b, "read_marker_poses", return_value={}) as detect:
            b.BoxNode.add_box(node, confirm=confirm, head_target=b.RECOGNITION_HEAD_RAD)
        confirm.assert_called_once()
        self.assertEqual(spin.call_count, 3)
        self.assertEqual(node.destroy_subscription.call_count, 2)
        detect.assert_called_once()

    def test_head_already_in_position_still_rechecks_before_detection(self):
        for lift in (0., .15):
            node = Mock(sim=False)
            node.read_head_position.side_effect = [0.785398, 0.785]
            node.detect_box_poses.return_value = None
            b.BoxNode.add_box(node, lift, head_target=b.RECOGNITION_HEAD_RAD)
            node.head_publisher.publish.assert_not_called()
            node.move_to_recognition.assert_called_once_with(lift, None)
            self.assertEqual([c.args for c in node.read_head_position.call_args_list], [(), (0.785,)])
            node.detect_box_poses.assert_called_once()

    def test_missing_initial_head_feedback(self):
        node = self.node
        node.read_head_position.return_value = None
        b.BoxNode.add_box(node, head_target=b.RECOGNITION_HEAD_RAD)
        node.head_publisher.publish.assert_not_called()
        node.move_to_recognition.assert_not_called()
        node.detect_box_poses.assert_not_called()

    def test_head_cancel_and_timeout_skip_detection(self):
        node = self.node
        b.BoxNode.add_box(node, confirm=lambda _: False, head_target=b.RECOGNITION_HEAD_RAD)
        node.head_publisher.publish.assert_not_called()
        node.move_to_recognition.assert_not_called()
        node.read_joints.return_value = {"body_joint1": 0., "body_joint2": 0.}
        node.read_head_position.side_effect = b.BoxNode.read_head_position.__get__(node)
        def initial_feedback(node, timeout_sec):
            node.create_subscription.call_args.args[2](SimpleNamespace(position=0.1))
        with patch.object(b.rclpy, "ok", return_value=True), patch.object(b, "HEAD_WAIT_SEC", 0.), \
                patch.object(b.rclpy, "spin_once", side_effect=initial_feedback):
            b.BoxNode.add_box(node, head_target=b.RECOGNITION_HEAD_RAD)
        node.read_head_position.assert_called_with(0.785)
        node.detect_box_poses.assert_not_called()

    def test_already_at_target(self):
        self.node.read_joints.return_value = {"body_joint1": .15, "body_joint2": 0.}
        with patch.object(b, "read_marker_poses", return_value={}) as detect:
            b.BoxNode.add_box(self.node, .15)
            self.node.plan_joint_motion.assert_not_called()
            detect.assert_called_once()

    def test_no_detection_after_cancel_collision_or_missed_target(self):
        node = self.node
        node.read_joints.return_value = self.start
        with patch.object(b, "read_marker_poses") as detect:
            b.BoxNode.add_box(node, .15, confirm=lambda _: False)
            node.plan_joint_motion.assert_not_called()
            node.validate_path.return_value = False
            b.BoxNode.add_box(node, .15)
            node.execute_trajectory.assert_not_called()
            node.validate_path.return_value = True
            b.BoxNode.add_box(node, .15)
            node.execute_trajectory.assert_called_once()
            detect.assert_not_called()


class TableTests(unittest.TestCase):
    def test_table_bounds(self):
        for thickness, bottom in ((.01, .75), (.07, .69)):
            with self.subTest(thickness=thickness), patch.object(b, "TABLE_SIZE_M", (.70, 2., thickness)):
                node = Mock()
                b.BoxNode.add_table(node)
                node.apply_scene.assert_called_once()
                table, = node.apply_scene.call_args.args
                self.assertEqual(table.header.frame_id, "moveit_base_link")
                self.assertEqual(table.operation, b.CollisionObject.ADD)
                slab, = table.primitives
                self.assertEqual(slab.type, b.SolidPrimitive.BOX)
                center = b.position_xyz(table.pose)
                half = np.array(slab.dimensions) / 2
                np.testing.assert_allclose(center - half, [.40, -1., bottom])
                np.testing.assert_allclose(center + half, [1.10, 1., .76])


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
            poses = b.read_marker_poses(node, (0, 1), b.MARKER_TOPIC)
            self.assertEqual({i: p.position.x for i, p in poses.items()}, {0: 0., 1: 1.})
            frames = iter([(1,), (1,)])
            self.assertEqual(list(b.read_marker_poses(node, (0, 1), b.MARKER_TOPIC)), [1])
            frames = iter([(0,), (0, 1), (1,)])
            self.assertEqual(list(b.read_marker_poses(node, (0, 1), b.MARKER_TOPIC)), [0, 1])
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


class RetreatTimingTests(unittest.TestCase):
    def test_local_slowdown_and_reverse(self):
        u = np.linspace(0., 1., 101)
        q = np.zeros((len(u), len(b.SHARED_PATH_JOINTS)))
        q[:, [0, 1, 2, 8]] = (3*u**2 - 2*u**3)[:, None] * [.02, .06, .3, -.3]
        q[50, 2] += .001
        path, _, _ = b.joint_path(u, q)
        for scale in (.3, .7, .1):
            with self.subTest(scale=scale), patch.object(b, "ARM_SPEED_SCALE", scale):
                trajectory, progress = b.time_retreat_path(q)
                points = trajectory.joint_trajectory.points
                self.assertEqual((progress[0], progress[-1]), (0., 1.))
                self.assertTrue(np.all(np.diff(progress) > 0))
                self.assertFalse(np.allclose(progress, np.linspace(0., 1., len(points))))
                samples = path(progress)
                for tr, expected in ((trajectory, samples), (b.reverse_joint_trajectory(trajectory), samples[::-1])):
                    pts = tr.joint_trajectory.points
                    np.testing.assert_array_equal(np.diff([b.point_time_ns(p) for p in pts]), 10_000_000)
                    np.testing.assert_allclose([p.positions for p in pts], expected, atol=1e-12)
                    v, a = b.retreat_peaks(tr)
                    self.assertLessEqual(v.max(), scale + 1e-9)
                    self.assertLessEqual(a.max(), scale + 1e-9)
                old = b.time_shared_body_path(u, q, scale)
                self.assertLess(len(points), len(old.joint_trajectory.points))

    def test_stationary_and_invalid_scales(self):
        q = np.zeros((4, len(b.SHARED_PATH_JOINTS)))
        trajectory, progress = b.time_retreat_path(q)
        np.testing.assert_allclose(progress, np.linspace(0., 1., 4))
        self.assertTrue(np.all(np.array(b.retreat_peaks(trajectory)) == 0))
        for scale in (0., 1.1, float("nan")):
            with patch.object(b, "ARM_SPEED_SCALE", scale), self.assertRaises(ValueError):
                b.time_retreat_path(q)


class RetreatTests(unittest.TestCase):
    def setUp(self):
        self.node = Mock(use_model=False)
        self.node.scene_boxes = {}
        self.node.marker_transforms.side_effect = lambda *args: b.BoxNode.marker_transforms(self.node, *args)
        self.node.select_marker.side_effect = lambda i: b.BoxNode.select_marker(self.node, i)
        self.node.select_marker(0)
        marker = b.make_pose([0.548, 0.002, 1.009], Rotation.from_euler("xyz", [6, -4, 3], degrees=True)
                             * b.LEVEL_ROTATION)
        pair = b.BoxNode.marker_and_box(self.node, b.pose_matrix(marker))
        self.assertTrue(b.BoxNode.apply_box(self.node, *pair, dict.fromkeys(b.GRASP_BASE_FRAMES, pair[1]), {}))
        self.starts = {frame: b.shifted_pose(self.node.frame_poses[frame], [0, 0, b.LIFT_M])
                       for _, _, frame, _ in b.ARMS}
        self.path = b.RigidRetreat(self.starts)

    def test_model_pick_no_fallback(self):
        node = self.node
        node.use_model = True
        node.fixed_pregrasp_candidates.side_effect = b.BoxNode.fixed_pregrasp_candidates.__get__(node)
        node._solve_ik.return_value = None
        seed = dict.fromkeys(b.SHARED_PATH_JOINTS, 0.)
        with patch.object(b, "predict_pick", return_value=(seed, "101000")) as predict:
            self.assertIsNone(b.BoxNode.plan_box_pick(node, {}, node.pick_moves[b.RELEASE_Z_M]))
        predict.assert_called_once_with(node.box_collision.pose)
        node._solve_ik.assert_called_once()
        self.assertEqual(node._solve_ik.call_args.args[0], "left_body")
        node.pregrasp_candidates.assert_not_called()
        node.plan_joint_motion.assert_not_called()

    def test_model_code_selects_only_one_mode_per_stage(self):
        node = self.node
        node.use_model = True
        node.model_modes = iter([False, True, True])
        node.plan_cartesian.return_value = node.plan_shared_body_line.return_value = None
        node.plan_rigid_retreat.return_value = None
        for _ in range(2):
            self.assertEqual(list(b.BoxNode.cartesian_candidates(node, {}, {}, {})), [])
        self.assertEqual(list(b.BoxNode.retreat_candidates(node, {}, self.path)), [])
        node.plan_cartesian.assert_called_once()
        node.plan_shared_body_line.assert_called_once()
        node.plan_rigid_retreat.assert_called_once_with({}, self.path, b.ARMS, True)

    def test_model_failure_reports_exact_stage_without_backtracking(self):
        node = self.node
        node.use_model = True
        node.plan_box_lines.side_effect = b.BoxNode.plan_box_lines.__get__(node)
        node.plan_box_transfers.side_effect = b.BoxNode.plan_box_transfers.__get__(node)
        node.fixed_pregrasp_candidates.return_value = [("dual_arm_body", b.SHARED_PATH_JOINTS, {}, "test")]
        trajectory = b.RobotTrajectory()
        trajectory.joint_trajectory.points = [b.JointTrajectoryPoint()]
        code = "001000"
        for height in (.6, .9):
            moves = b.pick_transfer_moves(height, b.RELEASE_Z_M)
            labels = ["双臂直线接近", *(label for label, _ in moves)]
            for i, action in enumerate(labels):
                with self.subTest(height=height, action=action), patch.object(b, "predict_pick", return_value=({}, code)):
                    # 前 i 段成功，当前段无解。继续尝试会耗尽 side_effect。
                    candidates = Mock(side_effect=[[trajectory]] * i + [[]])
                    node.cartesian_candidates = node.retreat_candidates = candidates
                    self.assertIsNone(b.BoxNode.plan_box_pick(node, {}, moves))
                    error = node.get_logger().error.call_args.args[0]
                    self.assertIn(f"编码 {code} 第 {i + 1}/6 段", error)
                    self.assertIn(action, error)
                    self.assertIn("躯干联动" if code[i] == "1" else "纯双臂", error)
                    self.assertEqual(candidates.call_count, i + 1)
        node.plan_joint_motion.assert_not_called()

    def test_box_min_x_matches_unpadded_corners(self):
        from itertools import product
        corners = np.array(list(product((-1, 1), repeat=3))) * np.array(b.BOX_SIZE_M) / 2
        for rotation in (Rotation.identity(), b.LEVEL_ROTATION, Rotation.from_euler("xyz", [.31, -.5, .7])):
            pose = b.make_pose([.65, .12, 1.1], rotation)
            self.assertAlmostEqual(b.box_min_x(pose), .65 + rotation.apply(corners)[:, 0].min())

    @patch("builtins.print")
    def test_near_box_rejects_whole_detection(self, output):
        for distances in ((.499, .6), (.6, .499)):
            node = Mock()
            node.marker_transforms.return_value = (1, {0: np.eye(4), 1: np.eye(4)}, {}, {})
            node.detect_box_poses.side_effect = lambda: b.BoxNode.box_poses(node, {}, {})
            with patch.object(b, "box_min_x", side_effect=distances):
                b.BoxNode.add_box(node)
            node.get_logger().error.assert_called_once()
            node.select_marker.assert_not_called()
            node.apply_box.assert_not_called()
            node.apply_scene.assert_not_called()
        self.assertEqual(output.call_count, 4)

    @patch("builtins.print")
    def test_highest_marker_and_scene_obstacles(self, output):
        node = self.node
        identity = b.make_pose([0, 0, 0], Rotation.identity())
        node.forward_poses.side_effect = lambda state, links: dict.fromkeys(links, identity)
        node.marker_and_box.side_effect = lambda matrix: b.BoxNode.marker_and_box(node, matrix)
        # 相机深度越小，基坐标系下越高。
        camera = b.pose_matrix(b.make_pose([1., 0, 2], Rotation.from_euler("x", np.pi)))
        detections = {i: b.make_pose([0, 0, z], Rotation.identity()) for i, z in enumerate((1.5, .8))}
        with patch.object(b, "load_extrinsics", return_value=(camera, 0.)), \
                patch.dict(b.MARKER_CALIBRATIONS[0], MARKER_FROM_POS_M=np.array(b.BOX_SIZE_M) / 2):
            poses, grasps, others = b.BoxNode.box_poses(node, detections, {b.HEAD_JOINT: 0.})
        self.assertEqual(node.marker_id, 1)
        for tag_id, box in ((0, others[0]), (1, poses[b.SCENE_FRAME][1])):
            output.assert_any_call(f"[{b.SCENE_FRAME}] 标签 {tag_id} 原始箱体最小 X = {b.box_min_x(box):.6f} m（不含保护层）")
        self.assertAlmostEqual(poses[b.SCENE_FRAME][0].position.z, 1.2)
        self.assertAlmostEqual(others[0].position.z, .5)
        node.apply_scene.side_effect = lambda *args: b.BoxNode.apply_scene(node, *args)
        future = node.scene_client.call_async.return_value
        future.exception.return_value = None
        future.result.return_value.success = True
        with patch.object(b.rclpy, "spin_until_future_complete"):
            self.assertTrue(b.BoxNode.apply_box(node, *poses[b.SCENE_FRAME], grasps, others))
            self.assertEqual(set(node.scene_boxes), {b.BOX_ID, "aruco_box_0"})
            regions = [m for m in node.box_regions.markers if m.action == b.Marker.ADD]
            self.assertEqual(len({(m.ns, m.id) for m in regions}), len(regions))
            node.apply_scene(b.CollisionObject(id=b.BOX_ID, operation=b.CollisionObject.REMOVE))
            self.assertEqual(set(node.scene_boxes), {"aruco_box_0"})
            self.assertTrue(b.BoxNode.apply_box(node, *poses[b.SCENE_FRAME], grasps, {}))
            self.assertEqual(set(node.scene_boxes), {b.BOX_ID})
            node.apply_scene(b.CollisionObject(operation=b.CollisionObject.REMOVE))
            self.assertFalse(node.scene_boxes)

    def test_pick_panels_only_in_pregrasp_request_and_no_box_restore(self):
        node = self.node
        node.apply_scene.side_effect = b.BoxNode.apply_scene.__get__(node)
        future = node.scene_client.call_async.return_value
        future.exception.return_value = None
        future.result.return_value.success = True
        boxes = {b.BOX_ID: node.box_collision, "aruco_box_1": b.box_collision_object(
            "aruco_box_1", node.box_collision.pose)}
        node.scene_boxes = boxes.copy()
        node.pick_obstacles = tuple(boxes.values())
        current = dict.fromkeys(b.ARM_JOINTS, 0.)
        node.pregrasp_candidates.return_value = [("dual_arm", b.ARM_JOINTS, current, "test")] * 2
        node.plan_box_lines.side_effect = b.BoxNode.plan_box_lines.__get__(node)
        node.plan_joint_motion.side_effect = b.BoxNode.plan_joint_motion.__get__(node)
        node._spin_until.return_value = False
        tr = b.RobotTrajectory()
        tr.joint_trajectory.points = [b.JointTrajectoryPoint()]
        node.plan_box_transfers.return_value = []

        def approach(*args, **kwargs):
            self.assertEqual(node.scene_boxes, {})
            return [tr]

        node.cartesian_candidates.side_effect = approach
        with patch.object(b.rclpy, "spin_until_future_complete"):
            self.assertIsNone(b.BoxNode.plan_box_pick(node, current, []))
        self.assertEqual(node.scene_boxes, {})
        node.scene_client.call_async.assert_called_once()
        objects = node.scene_client.call_async.call_args.args[0].scene.world.collision_objects
        self.assertEqual({obj.id for obj in objects}, set(boxes))
        self.assertTrue(all(obj.operation == b.CollisionObject.REMOVE for obj in objects))
        self.assertEqual(node.plan_client.send_goal_async.call_count, 2)
        for call in node.plan_client.send_goal_async.call_args_list:
            options = call.args[0].planning_options
            self.assertTrue(options.plan_only)
            diff = options.planning_scene_diff
            self.assertTrue(diff.is_diff and diff.robot_state.is_diff)
            self.assertEqual(diff.world.collision_objects, [*boxes.values(), *b.forward_side_panels("10")])

    def test_pick_stops_if_box_removal_fails(self):
        node = self.node
        node.scene_boxes = {b.BOX_ID: node.box_collision}
        node.pregrasp_candidates.return_value = [("dual_arm", b.ARM_JOINTS, {}, "test")]
        node.apply_scene.return_value = False
        self.assertIsNone(b.BoxNode.plan_box_pick(node, {}, []))
        node.plan_box_lines.assert_not_called()
        node.plan_joint_motion.assert_not_called()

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
            poses, boxes, others = b.BoxNode.box_poses(self.node, {0: marker}, {b.HEAD_JOINT: 0.})
        b.BoxNode.apply_box(self.node, *poses[b.SCENE_FRAME], boxes, others)
        self.node.pregrasp_candidates.return_value = []
        b.BoxNode.plan_box_pick(self.node, {}, [])
        pregrasp = self.node.pregrasp_candidates.call_args.args[1]
        for arm, (_, _, frame, side) in zip(("left", "right"), b.ARMS):
            _, box = self.node.marker_and_box(transforms[arm] @ b.pose_matrix(marker))
            expected = b.pose_matrix(box)
            expected[:3, 3] += expected[:3, :3] @ b.GRASP_OFFSETS[frame]
            np.testing.assert_allclose(b.pose_matrix(self.node.frame_poses[frame]), expected, atol=1e-12)
            expected[:3, 3] += expected[:3, 1] * side * .08
            np.testing.assert_allclose(b.pose_matrix(pregrasp[frame]), expected, atol=1e-12)

    def test_pick_plans_height_adjustment_before_execution(self):
        for release in (b.RELEASE_Z_M, b.HIGH_RELEASE_Z_M):
            for difference in (-.08, 0., .08):
                with self.subTest(release=release, difference=difference):
                    node = Mock(tag_frame="tag")
                    low = release + difference - .05
                    grasp = {frame: b.make_pose([.6, -side*.266, low + (side + 1)*.01], b.LEVEL_ROTATION)
                             for _, _, frame, side in b.ARMS}
                    boxes = {frame: b.shifted_pose(pose, -b.LEVEL_ROTATION.apply(b.GRASP_OFFSETS[frame]))
                             for frame, pose in grasp.items()}
                    node.scene_boxes = {}
                    marker = next(iter(grasp.values()))
                    self.assertTrue(b.BoxNode.apply_box(node, marker, marker, boxes, {}))
                    node.scene_boxes = {b.BOX_ID: node.box_collision, "aruco_box_1": b.box_collision_object(
                        "aruco_box_1", marker)}
                    cached = node.pick_moves[release]
                    node.plan_box_pick.assert_not_called()
                    node.box_transfer_moves.side_effect = b.BoxNode.box_transfer_moves.__get__(node)
                    node.plan_box_transfers.side_effect = b.BoxNode.plan_box_transfers.__get__(node)
                    node.read_joints.return_value = {}
                    tr = b.RobotTrajectory()
                    tr.joint_trajectory.points = [b.JointTrajectoryPoint()]
                    node.cartesian_candidates.return_value = [tr]
                    node.retreat_candidates.return_value = [tr]
                    events = []

                    def plan(current, moves):
                        self.assertIs(moves, cached)
                        lines = node.plan_box_transfers(current, grasp, moves)
                        retreat = node.retreat_candidates.call_args.args[1]
                        node.tcp_poses.return_value = retreat.poses(1.)
                        self.assertAlmostEqual(retreat.end[2], release + max(0., difference))
                        self.assertAlmostEqual(min(p.position.z for p in lines[0][3][1].values()), low + .05)
                        for stage, z in zip(lines[-3:], (release, release - .05, release - .05)):
                            for pose in stage[3][1].values():
                                self.assertAlmostEqual(pose.position.z, z)
                        events.append("planned")
                        return [("ready", tr, current, None), ("approach", tr, current, None), *lines]

                    node.apply_scene.reset_mock()
                    node.plan_box_pick.side_effect = plan
                    node.command_claw.side_effect = events.append
                    node.wait_for_claw.side_effect = lambda value: events.append(value) or True
                    node.execute_trajectory.side_effect = lambda tr, label, start: events.append(label) or True
                    with patch.object(b, "retreat_peaks", return_value=([], [])), patch("builtins.print"):
                        stages = b.BoxNode._pick_box(node, None, release)
                    node.apply_scene.assert_not_called()
                    self.assertEqual(len(stages), 6 if difference == 0 else 7)
                    retreat_index = 4 if difference < 0 else 3
                    self.assertIn("后退", stages[retreat_index][0])
                    if difference < 0:
                        self.assertIn("补抬", stages[3][0])
                    if difference > 0:
                        self.assertIn("下降", stages[4][0])
                    labels = [stage[0] for stage in stages]
                    self.assertEqual(events, ["planned", b.CLAW_OPEN, *labels[:3], b.CLAW_CLOSED,
                                              *labels[3:-2], b.CLAW_OPEN, *labels[-2:]])
                    node.prepare_transfer_for_execution.assert_not_called()

    def test_placement_distance_and_fixed_release_moves(self):
        moves = b.BoxNode.box_transfer_moves(self.node)
        self.assertEqual(moves[3][1], ((0., 0., -.050),) * 2)
        self.assertEqual(moves[4][1], ((0., .08, 0.), (0., -.08, 0.)))
        for left, right, distance in [(1.104, 1.11, .366), (1.10, 1.054, .316), (1.154, 1.154, .416)]:
            moves = b.pick_transfer_moves(min(left, right), b.RELEASE_Z_M)
            self.assertIsNone(moves[1][1])
            for offset in moves[2][1]:
                self.assertAlmostEqual(offset[2], -distance)
        moves = b.pick_transfer_moves(.72, b.RELEASE_Z_M)
        self.assertAlmostEqual(moves[1][1][0][2], .018)
        self.assertIsNone(moves[2][1])

    def test_recognition_selects_both_routes_before_ik(self):
        node = self.node
        marker = node.frame_poses[node.tag_frame]
        boxes = {frame: b.make_pose([.6, 0., .85 - b.GRASP_OFFSETS[frame][0]], b.LEVEL_ROTATION)
                 for _, _, frame, _ in b.ARMS}
        self.assertTrue(b.BoxNode.apply_box(node, marker, marker, boxes, {}))
        node._solve_ik.assert_not_called()
        node.plan_box_transfers.assert_not_called()
        low = node.pick_moves[b.RELEASE_Z_M]
        high = node.pick_moves[b.HIGH_RELEASE_Z_M]
        self.assertIsNone(low[1][1])
        self.assertAlmostEqual(low[2][1][0][2], -.162)
        self.assertAlmostEqual(high[1][1][0][2], .133)
        self.assertIsNone(high[2][1])
        self.assertEqual(low[3:], high[3:])

    def test_high_release_only_changes_descent(self):
        high = b.pick_transfer_moves(1.104, b.HIGH_RELEASE_Z_M)
        normal = b.pick_transfer_moves(1.104, b.RELEASE_Z_M)
        self.assertEqual(high[:2] + high[3:], normal[:2] + normal[3:])
        for moves, distance, end_z in ((high, .071, .983), (normal, .366, .688)):
            self.assertAlmostEqual(moves[2][1][0][2], -distance)
            self.assertAlmostEqual(1.104 - distance + moves[3][1][0][2], end_z)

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
            np.testing.assert_allclose(b.position_xyz(pose), [.276, y, min(heights)])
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
        np.testing.assert_allclose(a[:3, 3], [.276, .269, height], atol=1e-12)
        np.testing.assert_allclose(c[:3, 3], [.276, -.269, height], atol=1e-12)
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
            trajectory, progress = b.BoxNode.plan_rigid_retreat(self.node, start, self.path, b.ARMS, use_body)
            self.assertTrue(b.BoxNode.validate_path(self.node, trajectory, start, retreat=self.path, progress=progress))
            self.assertFalse(b.BoxNode.validate_path(self.node, trajectory, start, retreat=self.path,
                                                     progress=np.linspace(0., 1., len(progress))))
            reverse = b.reverse_joint_trajectory(trajectory)
            self.assertTrue(self.path.matches(decode(b.trajectory_state(start, reverse, -1)), 0.))
            points = trajectory.joint_trajectory.points
            points[len(points) // 2].positions[-6] += .003
            self.assertFalse(b.BoxNode.validate_path(self.node, trajectory, start, retreat=self.path, progress=progress))


if __name__ == "__main__":
    unittest.main()
