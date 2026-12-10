"""Exercise actual Xacro expansion using source-tree package paths."""

import math
from pathlib import Path
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

import xacro


ROOT = Path(__file__).resolve().parents[1]
# Test data aligned to the nominal URDF, not parameters exported from a controller.
NOMINAL_ROWS = (
    (0, 0, 147, 0),
    (90, 0, 0, -90),
    (0, -427, 0, 0),
    (0, -357, 141, -90),
    (90, 0, 116, 0),
    (-90, 0, 105, 0),
)


def table(rows):
    return ";".join(",".join(map(str, row)) for row in rows)


def multiply(a, b):
    return tuple(tuple(sum(x * y for x, y in zip(row, col)) for col in zip(*b)) for row in a)


def rx(angle):
    s, c = math.sin(angle), math.cos(angle)
    return ((1, 0, 0), (0, c, -s), (0, s, c))


def ry(angle):
    s, c = math.sin(angle), math.cos(angle)
    return ((c, 0, s), (0, 1, 0), (-s, 0, c))


def rz(angle):
    s, c = math.sin(angle), math.cos(angle)
    return ((c, -s, 0), (s, c, 0), (0, 0, 1))


def origin(robot, joint):
    return robot.find(f"joint[@name='{joint}']/origin").attrib


class Cr5MdhTest(unittest.TestCase):
    def expand(self, package, **args):
        with patch("xacro.substitution_args._eval_find", side_effect=lambda name: str(ROOT / name)):
            doc = xacro.process_file(str(ROOT / package / "xacro/robot.xacro"), mappings=args)
        return ET.fromstring(doc.toxml())

    def assert_numbers_close(self, actual, expected, delta=1e-12):
        for received, wanted in zip(actual, expected, strict=True):
            self.assertAlmostEqual(received, wanted, delta=delta)

    def test_default_and_explicit_nominal_tables_generate_identical_urdf(self):
        nominal = table(NOMINAL_ROWS)
        for package, args in (
            ("cr5_description", {"arm_mdh": nominal}),
            ("cr5_dual_description", {"left_arm_mdh": nominal, "right_arm_mdh": nominal}),
        ):
            with self.subTest(package=package):
                default = self.expand(package)
                explicit = self.expand(package, **args)
                self.assertEqual(ET.tostring(default), ET.tostring(explicit))

    def test_joint_transform_uses_calibrated_geometry_and_nominal_theta(self):
        rows = ((35, 32, 15, 28), (-90, -24, 8, 0), NOMINAL_ROWS[2], (30, -357, 141, 42), *NOMINAL_ROWS[4:])
        calibrated = self.expand("cr5_description", arm_mdh=table(rows))
        for index, (alpha_deg, a, d, _) in enumerate(rows, 1):
            alpha, theta = map(math.radians, (alpha_deg, NOMINAL_ROWS[index - 1][3]))
            tf = origin(calibrated, f"joint{index}")
            roll, pitch, yaw = map(float, tf["rpy"].split())
            rotation = multiply(multiply(rz(yaw), ry(pitch)), rx(roll))
            for actual, expected in zip(rotation, multiply(rx(alpha), rz(theta)), strict=True):
                self.assert_numbers_close(actual, expected)
            self.assert_numbers_close(
                map(float, tf["xyz"].split()),
                (a * 0.001, -d * 0.001 * math.sin(alpha), d * 0.001 * math.cos(alpha)),
            )

    def test_changing_only_theta_does_not_change_the_urdf(self):
        nominal = table(NOMINAL_ROWS)
        alternate = table([(*row[:3], row[3] + 17.5) for row in NOMINAL_ROWS])
        for package, key in (
            ("cr5_description", "arm_mdh"),
            ("cr5_dual_description", "left_arm_mdh"),
            ("cr5_dual_description", "right_arm_mdh"),
        ):
            with self.subTest(package=package, key=key):
                before = self.expand(package, **{key: nominal})
                after = self.expand(package, **{key: alternate})
                self.assertEqual(ET.tostring(before), ET.tostring(after))

    def test_dual_left_and_right_are_independent(self):
        default = self.expand("cr5_dual_description")
        left_rows = ((0, 0, 150, 0), *NOMINAL_ROWS[1:])
        right_rows = ((0, 0, 149, 0), *NOMINAL_ROWS[1:])
        for configured_side, rows in (("left", left_rows), ("right", right_rows)):
            with self.subTest(configured_side=configured_side):
                calibrated = self.expand("cr5_dual_description", **{f"{configured_side}_arm_mdh": table(rows)})
                for side in ("left", "right"):
                    self.assertEqual(origin(default, f"{side}_arm_mount"), origin(calibrated, f"{side}_arm_mount"))
                    self.assertEqual(origin(default, f"{side}_Link6-tcp"), origin(calibrated, f"{side}_Link6-tcp"))
                    for index in range(1, 7):
                        joint = f"{side}_joint{index}"
                        if side != configured_side:
                            self.assertEqual(origin(calibrated, joint), origin(default, joint))
                        elif index == 1:
                            self.assertAlmostEqual(float(origin(calibrated, joint)["xyz"].split()[2]), rows[0][2] * 0.001)

    def test_invalid_supplied_table_does_not_fall_back(self):
        cases = (
            (table(NOMINAL_ROWS[:5]), "expected six MDH rows"),
            (table(((0, 0, 147), *NOMINAL_ROWS[1:])), "expected \\[alpha_deg"),
            (table(((0, 0, 147, "NaN"), *NOMINAL_ROWS[1:])), "must be finite"),
        )
        for bad, message in cases:
            with self.subTest(message=message):
                with self.assertRaisesRegex(xacro.XacroException, message):
                    self.expand("cr5_description", arm_mdh=bad)


if __name__ == "__main__":
    unittest.main()
