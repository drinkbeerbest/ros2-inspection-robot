"""Asset checks that run without a ROS or Gazebo installation."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
BRINGUP = ROOT / 'src' / 'inspection_bringup'
ASSETS = BRINGUP / 'models' / 'lab_assets'
sys.path.insert(0, str(ROOT / 'src' / 'inspection_scheduler'))
from inspection_scheduler import indicator as led  # noqa: E402


def world(suffix):
    return ET.parse(BRINGUP / 'worlds' / f'lab_inspection{suffix}.world').find('world')


def config(stem):
    return yaml.safe_load((BRINGUP / 'config' / f'{stem}.yaml').read_text())


def collisions(scene):
    return [(m.get('name'), m.findtext('pose'), link.findtext('pose'), ET.tostring(c))
            for m in scene.iter('model') for link in m.findall('link')
            for c in link.findall('collision')]


class LabTest(unittest.TestCase):
    def test_navigation(self):
        standard, lite = world(''), world('_lite')
        self.assertEqual(len(collisions(standard)), 28)  # floor, 18 fixed bodies, 9 furnishings
        self.assertEqual(collisions(standard), collisions(lite))
        for scene in (standard, lite):
            self.assertEqual(scene.findtext('scene/shadows'), 'false')
            self.assertIsNone(scene.find('.//collision/geometry/mesh'))
            self.assertEqual(len(scene.findall('.//visual/geometry/mesh')), 2)

    def test_blockers(self):
        normal, lite = config('lab_blockers'), config('lab_blockers_lite')
        self.assertEqual(normal.keys(), lite.keys())
        for key in normal:
            if 'size' in normal[key]:
                self.assertEqual(normal[key], lite[key])
                self.assertEqual(len(normal[key]['size']), 3)
                self.assertGreater(min(normal[key]['size']), 0)
                continue

            def load_model(entry):
                path = BRINGUP / 'config' / entry.pop('model')
                model = ET.parse(path)
                self.assertEqual(model.find('model').get('name'), path.stem.removesuffix('_lite'))
                return model.getroot()

            full, light = load_model(normal[key]), load_model(lite[key])
            self.assertEqual(normal[key], lite[key])
            self.assertEqual(len(collisions(full)), 1)
            self.assertEqual(collisions(full), collisions(light))
            self.assertIsNone(light.find('.//plugin'))
            if key == 'corridor_crossing':
                self.assertEqual(full.findtext('.//plugin/walking'), 'true')
                self.assertEqual(normal[key]['crossing_seconds'], 3.5)

    def test_camera_and_targets(self):
        robot = ET.parse(BRINGUP / 'models' / 'lab_robot.urdf')
        cam = robot.find(".//sensor[@type='camera']")
        self.assertEqual(cam.findtext('update_rate'), '5')
        self.assertEqual([cam.findtext('camera/image/' + k) for k in ('width', 'height')],
                         ['640', '480'])
        camera_height = float(robot.find("joint[@name='inspection_camera_joint']/origin")
                              .get('xyz').split()[2])
        self.assertAlmostEqual(camera_height, 0.69)
        tasks = config('lab_tasks')['tasks']
        self.assertEqual({t['asset_id'] for t in tasks},
                         {'NET-R01', 'PWR-C01', 'LAB-E01', 'ENV-S01'})
        for suffix in ('', '_lite'):
            scene = world(suffix)
            for t in tasks:
                asset = t['asset_id']
                tag = scene.find(f"model[@name='tag_{asset}']")
                x, y, *_ = map(float, tag.findtext('pose').split())
                self.assertAlmostEqual(math.atan2(y - t['y'], x - t['x']), t['yaw'])
                self.assertTrue(0.9 <= math.hypot(y - t['y'], x - t['x']) <= 1.05)
                visual = tag.find("link/visual[@name='qr']")
                pose = list(map(float, visual.findtext('pose').split()))
                self.assertEqual(pose[2], camera_height)
                self.assertAlmostEqual(pose[5], t['yaw'] - math.pi / 2, places=5)
                self.assertEqual(visual.findtext('geometry/plane/size'), '0.60 0.60')
                self.assertEqual(visual.findtext('material/script/name'), 'Lab/' + asset)
                self.assertTrue((BRINGUP / 'models' / 'lab_tags' / 'materials' /
                                 'textures' / (asset + '.png')).is_file())

    def test_visual_budget(self):
        ns = {'c': 'http://www.collada.org/2005/11/COLLADASchema'}
        counts = {}
        for path in ASSETS.glob('*.dae'):
            dae = ET.parse(path)
            image = dae.findtext('.//c:image/c:init_from', namespaces=ns)
            self.assertTrue((ASSETS / image).is_file())
            mesh = dae.find('.//c:mesh', ns)
            tri = mesh.find('c:triangles', ns)
            counts[path.name] = int(tri.get('count'))
            idx = list(map(int, tri.findtext('c:p', namespaces=ns).split()))
            self.assertEqual(len(idx), counts[path.name] * 9)
            for offset, source in enumerate(('pos', 'norm', 'uv')):
                accessor = mesh.find(f"c:source[@id='{source}']//c:accessor", ns)
                self.assertGreaterEqual(min(idx[offset::3]), 0)
                self.assertLess(max(idx[offset::3]), int(accessor.get('count')))
        totals = []
        robot = ET.parse(BRINGUP / 'models' / 'lab_robot.urdf')
        chassis = Path(robot.find('.//mesh').get('filename')).name
        for suffix in ('', '_lite'):
            models = {entry['model'] for entry in config('lab_blockers' + suffix).values()
                      if 'model' in entry}
            scenes = [world(suffix)] + [ET.parse(BRINGUP / 'config' / p) for p in models]
            uris = [m.text for s in scenes for m in s.findall('.//mesh/uri')]
            self.assertTrue(all(u.startswith('model://lab_assets/') for u in uris))
            totals.append(counts[chassis] + sum(counts[Path(u).name] for u in uris))
        self.assertLess(totals[0], 40000)
        self.assertLess(totals[1], totals[0])


class IndicatorTest(unittest.TestCase):
    def test_transitions_and_stale_task(self):
        indicator = led.Indicator()
        task = SimpleNamespace(task_id='A')
        state = SimpleNamespace(task_id='A', sustained_block=False, phase='BLOCKED')

        def color(now, current=task, checking=False, finished=False, complete=False):
            return indicator.color(now, state, current, checking, finished, complete)

        self.assertEqual(color(0, None), led.WHITE)
        self.assertEqual(indicator.color(0, None, None, False, False, False, True), led.RED)
        self.assertEqual(color(0), led.AMBER)
        state.sustained_block = True
        self.assertEqual(color(0), led.RED)
        indicator.event('suspend', 1)
        self.assertEqual(color(2), led.BLUE)
        state.task_id = 'B'
        self.assertEqual(color(2.3), led.GREEN)
        indicator.event('at_station', 3)
        self.assertEqual(color(3.5), led.PURPLE)
        self.assertEqual(color(4, checking=True), led.PURPLE)
        self.assertEqual(color(4, finished=True), led.RED)
        self.assertEqual(color(4, finished=True, complete=True), led.GREEN)
        self.assertEqual(color(4.5, finished=True, complete=True), led.DIM)
