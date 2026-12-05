"""Offline tests for touch, if/else, shapes, blends, named poses, completion logic. Never contact an UR5e or Ollama."""

import os
import tempfile
import unittest

import limits as L
import poses as PO
import robot_sender as R


def build(steps, state, refs=None):
    s, f = R.resolve_plan({"steps": steps}, state, refs=refs or {"start": list(state.pose)})
    codes = {x["id"]: R.expected_line(x) for x in s}
    res, _ = R.validate_candidate(s, codes, state, f)
    return s, res


class TouchAndBranchTests(unittest.TestCase):
    def setUp(self):
        self.state = R.Robot(dry_run=True).get_state()

    def test_touch_return_keeps_pose_known(self):
        _s, res = build([{"action": "touch", "params": {"direction": "-Z", "max_distance_m": 0.05}},
                         {"action": "movel", "params": {"delta_xyz_m": [0, 0, 0.01]}}], self.state)
        self.assertTrue(res.ok, res.summary())
        self.assertTrue(res.has_touch)

    def test_touch_stay_then_relative_move_is_refused(self):
        _s, res = build([{"action": "touch", "params": {"direction": "-Z", "max_distance_m": 0.05, "after": "stay"}},
                         {"action": "movel", "params": {"delta_xyz_m": [0, 0, 0.01]}}], self.state)
        self.assertFalse(res.ok)

    def test_touch_stay_then_absolute_move_validates_all_contact_points(self):
        _s, res = build([{"action": "touch", "params": {"direction": "-Z", "max_distance_m": 0.05, "after": "stay"}},
                         {"action": "movel", "params": {"pose_ref": "start"}}], self.state)
        self.assertTrue(res.ok, res.summary())
        self.assertEqual(res.paths, len(R.TOUCH_STAY_OUTCOMES))

    def test_touch_stroke_is_shortened_to_the_room(self):
        steps, res = build([{"action": "touch", "params": {"direction": "-Z", "max_distance_m": 0.30}}], self.state)
        self.assertTrue(res.ok, res.summary())
        self.assertLess(steps[0]["params"]["max_d"], 0.30)

    def test_if_else_both_branches_validated(self):
        _s, res = build([{"action": "touch", "params": {"direction": "-Z", "max_distance_m": 0.05}},
                         {"action": "if", "params": {"condition": {"touched": True},
                                                     "then": [{"action": "sleep", "params": {"seconds": 1}}],
                                                     "else": [{"action": "gripper", "params": {"width_mm": 30, "force_n": 20}}]}}],
                        self.state)
        self.assertTrue(res.ok, res.summary())
        self.assertEqual(res.paths, 2)
        self.assertEqual(res.body_lines[1], "if touched():")
        self.assertEqual(res.body_lines[-1], "end")

    def test_bad_branch_is_found(self):
        _s, res = build([{"action": "if", "params": {"condition": {"digital_in": 1},
                                                     "then": [{"action": "sleep", "params": {"seconds": 1}}],
                                                     "else": [{"action": "sleep", "params": {"seconds": 999}}]}}], self.state)
        self.assertFalse(res.ok)

    def test_condition_needs_earlier_touch(self):
        _s, res = build([{"action": "if", "params": {"condition": {"touched": True},
                                                     "then": [{"action": "sleep", "params": {"seconds": 1}}]}}], self.state)
        self.assertFalse(res.ok)

    def test_unbalanced_program_is_refused(self):
        self.assertFalse(R.validate_body(["if digital_in(0):", "sleep(1.0)"], self.state).ok)
        self.assertFalse(R.validate_body(["else:", "end"], self.state).ok)

    def test_urscript_has_guarded_touch_loop_and_branches(self):
        lines = ["touch([0.0, 0.0, -1.0], max_d=0.05, v=0.01, a=0.05, force=10.0, retract=0.005, mode=return)",
                 "if touched():", "sleep(1.0)", "end"]
        self.assertTrue(R.validate_body(lines, self.state).ok)
        script = R.build_urscript(lines, 42)
        for part in ("zero_ftsensor()", "get_tcp_force()", "stopl(", "movel(ai_t_start", "if ai_touch_hit:",
                     "write_output_integer_register(0, 42)"):
            self.assertIn(part, script)


class ShapeTests(unittest.TestCase):
    def setUp(self):
        self.state = R.Robot(dry_run=True).get_state()

    def test_every_shape_type_validates(self):
        specs = [{"type": "rectangle", "width_m": 0.05, "height_m": 0.03},
                 {"type": "ellipse", "radius_a_m": 0.03, "radius_b_m": 0.02},
                 {"type": "star", "outer_radius_m": 0.03},
                 {"type": "spiral", "radius_m": 0.03, "turns": 2},
                 {"type": "helix", "axis_dir": "-Z", "center_dir": "+X", "radius_m": 0.02, "turns": 2, "height_m": 0.02},
                 {"type": "zigzag", "dir1": "+X", "dir2": "-Y", "length_m": 0.05, "step_m": 0.01, "rows": 4},
                 {"type": "figure8", "width_m": 0.06, "height_m": 0.02},
                 {"type": "heart", "plane": "XZ", "dir1": "+X", "dir2": "+Z", "size_m": 0.05},
                 {"type": "polyline", "points_mm": [[20, 0], [20, 20]], "close": True}]
        for sp in specs:
            with self.subTest(shape=sp["type"]):
                _s, res = build([{"action": "shape", "params": {"shape": sp}}], self.state)
                self.assertTrue(res.ok, res.summary())

    def test_closed_shape_ends_on_start(self):
        steps, _res = build([{"action": "shape", "params": {"shape": {"type": "ellipse", "radius_m": 0.02}}}], self.state)
        self.assertEqual(steps[-1]["params"]["pose"][:3], [round(x, 9) for x in self.state.pose[:3]])
        self.assertNotIn("r", steps[-1]["params"])          # the last point is a real stop

    def test_blend_before_a_stop_is_refused(self):
        _s, res = build([{"action": "movel", "params": {"delta_xyz_m": [0.02, 0, 0], "blend_m": 0.002}},
                         {"action": "sleep", "params": {"seconds": 1}}], self.state)
        self.assertFalse(res.ok)

    def test_shapes_and_nested_repeat(self):
        _s, res = build([{"action": "repeat", "params": {"count": 2, "body": [
            {"action": "polygon", "params": {"polygon": {"sides": 3, "side_m": 0.02, "plane": "XY", "start_direction": "+X"}}},
            {"action": "repeat", "params": {"count": 2, "body": [{"action": "movel", "params": {"delta_xyz_m": [0, 0, 0.003]}}]}}]}}],
            self.state)
        self.assertTrue(res.ok, res.summary())
        self.assertEqual(len(res.body_lines), 2 * (3 + 2))


class PoseAndCompletionTests(unittest.TestCase):
    def test_named_pose_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            old = L.POSES_FILE
            L.POSES_FILE = os.path.join(d, "poses.json")
            try:
                self.assertTrue(PO.save("above_box", [0.4, 0.0, 0.3, 0, 3.14, 0])[0])
                self.assertFalse(PO.save("start", [0.4, 0.0, 0.3, 0, 3.14, 0])[0])
                self.assertIn("above_box", PO.load())
                self.assertTrue(PO.delete("above_box")[0])
                self.assertEqual(PO.load(), {})
            finally:
                L.POSES_FILE = old

    def test_program_ending_with_movej_has_a_joint_target(self):
        st = R.Robot(dry_run=True).get_state()
        _s, res = build([{"action": "movej", "params": {"base_rotate": {"angle_deg": 30, "via": "+Y"}}}], st)
        self.assertTrue(res.ok, res.summary())
        self.assertIsNotNone(res.final_joint_target)


if __name__ == "__main__":
    unittest.main()
