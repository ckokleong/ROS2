from pathlib import Path
import unittest

import yaml


CONFIG = Path(__file__).resolve().parents[1] / "config"


def load(name):
    with (CONFIG / name).open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


class NavigationParametersTest(unittest.TestCase):
    def test_slam_frames_match_navigation(self):
        slam = load("slam_params.yaml")["slam_toolbox"]["ros__parameters"]
        for name in ("nav2_params.yaml", "nav2_holonomic_params.yaml"):
            nav = load(name)
            amcl = nav["amcl"]["ros__parameters"]
            self.assertEqual(slam["odom_frame"], amcl["odom_frame_id"])
            self.assertEqual(slam["map_frame"], amcl["global_frame_id"])
            self.assertEqual(slam["base_frame"], amcl["base_frame_id"])
            self.assertEqual(slam["scan_topic"], amcl["scan_topic"])

    def test_drivetrain_profiles_enable_correct_lateral_motion(self):
        for name, holonomic in (("nav2_params.yaml", False), ("nav2_holonomic_params.yaml", True)):
            nav = load(name)
            follow = nav["controller_server"]["ros__parameters"]["FollowPath"]
            smoother = nav["velocity_smoother"]["ros__parameters"]
            if holonomic:
                self.assertLess(follow["min_vel_y"], 0)
                self.assertGreater(follow["max_vel_y"], 0)
                self.assertGreater(smoother["max_velocity"][1], 0)
            else:
                self.assertEqual(follow["min_vel_y"], 0)
                self.assertEqual(follow["max_vel_y"], 0)
                self.assertEqual(smoother["max_velocity"][1], 0)


if __name__ == "__main__":
    unittest.main()
