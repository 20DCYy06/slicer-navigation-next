from pathlib import Path
import unittest
from xml.etree import ElementTree

import yaml


ROOT = Path(__file__).resolve().parents[1] / 'src'


class LocalCostmapProfileTest(unittest.TestCase):
    def test_measured_vehicle_footprint_includes_antenna_width(self):
        for profile in (
            'motion.yaml',
            'motion_c30d_v110_field.yaml',
            'motion_c30d_v110_speed_020.yaml',
            'motion_c30d_v110_speed_step.yaml',
        ):
            with self.subTest(profile=profile):
                motion_path = ROOT / 'slicer_bringup/config' / profile
                motion = yaml.safe_load(motion_path.read_text())
                self.assertEqual(motion['footprint'], [
                    [-.175, -.180], [.105, -.180], [.105, .180], [-.175, .180],
                ])

    def test_local_profiles_override_master_and_obstacle_tracking_together(self):
        for launch, local in (('navigation.launch', 'local_costmap'),
                              ('guard_costmap.launch', 'costmaps/local_costmap')):
            root = ElementTree.parse(ROOT / 'slicer_navigation/launch' / launch)
            defaults = {node.get('name'): node.get('default') for node in root.iter('arg')}
            params = {node.get('name'): node for node in root.iter('param')}
            self.assertEqual(defaults['local_track_unknown_space'], 'true')
            self.assertEqual(float(defaults['local_footprint_padding']), 0.)
            for namespace in (local, local + '/obstacle_layer'):
                setting = params[namespace + '/track_unknown_space']
                self.assertEqual(setting.get('type'), 'bool')
                self.assertEqual(setting.get('value'), '$(arg local_track_unknown_space)')
            self.assertEqual(params[local + '/footprint_padding'].get('value'), '$(arg local_footprint_padding)')
            self.assertNotIn('global_costmap/track_unknown_space', params)
