#!/usr/bin/env python3
# Copyright 2023 The DeepWay Authors. All Rights Reserved.

"""Check replay routing without starting Pavaro or modifying replay assets."""

from pathlib import Path
import re
import subprocess
import unittest


ROOT = Path(__file__).resolve().parents[5]
VIRTUAL = "/pnc/safety/virtual_scene/prediction"
REPLAY_VIRTUAL = "/safety_replay" + VIRTUAL
SCRIPT = (ROOT / "script/safety_guardian_close_logsim.sh").read_text()
# Execute only manifest definitions, never the startup/configuration code.
MANIFEST = SCRIPT[SCRIPT.index("SAFETY_CLOSE_TOPIC_MANIFEST=("):
                  SCRIPT.index('\nMODE="hybrid"')]
NORMALIZER = (ROOT / "modules/simulator/safety_guardian_close_loop/"
              "coordinate_normalizer_component.cc").read_text()


class VirtualPredictionRoutingTest(unittest.TestCase):
    def manifest(self, command):
        return subprocess.run(
            ["bash", "-c", MANIFEST + "\n" + command],
            text=True, capture_output=True, check=False)

    def test_both_modes_isolate_recorded_virtual_predictions(self):
        for mode in ("hybrid", "full"):
            with self.subTest(mode=mode):
                result = self.manifest(f"safety_close_manifest_maps {mode}")
                self.assertEqual(result.returncode, 0, result.stderr)
                mappings = dict(line.split("=", 1)
                                for line in result.stdout.splitlines())
                self.assertEqual(mappings[VIRTUAL], REPLAY_VIRTUAL)
                self.assertNotEqual(mappings[VIRTUAL],
                                    mappings["/perception/em/prediction"])

    def test_missing_optional_virtual_topic_does_not_block_real_bags(self):
        topics = ("/localization/output",
                  "/data_interface/chassis/chassis_info",
                  "/data_interface/chassis/vehicle_body",
                  "/perception/em/prediction")
        baginfo = "\n".join(f"topic : {topic} / count : 1" for topic in topics)
        result = self.manifest(
            "safety_close_manifest_preflight '" + baginfo + "'")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn(VIRTUAL, result.stderr)

    def test_replay_only_relay_uses_shared_prediction_transform(self):
        registrations = re.findall(
            r"AddTransformIo<perception_em_msgs::msg::PredictionObstacles>"
            r"\(\s*\"([^\"]+)\",\s*\"([^\"]+)\",(.*?)\}\);",
            NORMALIZER, flags=re.DOTALL)
        routes = {source: (target, callback)
                  for source, target, callback in registrations}
        self.assertIn(REPLAY_VIRTUAL, routes)
        target, callback = routes[REPLAY_VIRTUAL]
        self.assertEqual(target, VIRTUAL)
        self.assertIn("TransformPrediction(msg, target, transform)", callback)
        # Live virtual messages stay on the output; they cannot feed this relay
        # back into itself or leak into the real perception topic.
        self.assertNotIn(VIRTUAL, routes)
        self.assertNotIn("publish_original_on_transform_gap", callback)
        self.assertEqual(len([r for r in registrations
                              if r[0] == REPLAY_VIRTUAL]), 1)

    def test_topic_changes_invalidate_the_remapped_bag_cache(self):
        cache_key_code = SCRIPT.split("cache_key=$(", 1)[1].split(
            'cache_dir=', 1)[0]
        self.assertIn('"${remap_entries[@]}"', cache_key_code)


if __name__ == "__main__":
    unittest.main()
