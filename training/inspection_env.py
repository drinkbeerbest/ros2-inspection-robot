"""Event-driven four-stop Gymnasium surrogate. No ROS/Gazebo dependency."""
from functools import lru_cache
import math
import json
from pathlib import Path
import sys

import gymnasium as gym
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/inspection_scheduler'))
from inspection_scheduler.dqn_policy import (
    DIM, WAIT, DETOUR, WAIT_SECONDS, Station, Encounter, encode)
from inspection_scheduler.map_features import MapGeometry
from inspection_scheduler.model import CostModel

SCENES = ('clear', 'crossing', 'maintenance', 'partial_block', 'slow_crossing',
          'long_detour', 'changing', 'mixed')


@lru_cache(maxsize=1)
def routes():
    folder = ROOT / 'src/inspection_bringup'
    tasks = yaml.safe_load((folder / 'config/lab_tasks.yaml').read_text())['tasks']
    grid = MapGeometry(folder / 'maps/lab_inspection.yaml')
    model = CostModel.load(ROOT / 'src/inspection_scheduler/models/cost_model.json')
    points = [(t['x'], t['y']) for t in tasks] + [(0., 4.2)]
    paths = {}
    for i, start in enumerate(points):
        for j, end in enumerate(points[:4]):
            if i != j:
                f = grid.features(start, end)
                assert f['reachable']
                cost = model.predict(f)['predicted_cost']
                paths[i, j] = (grid.plan(start, end), f['path_len'], cost)
    return points, paths, [t['priority'] for t in tasks]


class InspectionEnv(gym.Env):
    """One step ends at a blockage, wait expiry or station verification.

    Legs follow the lab grid. Blocked-leg bypass length and clearance times are
    sampled, not simulated by a physics engine. Only observations reach the policy.
    """
    def __init__(self, calibration=None):
        super().__init__()
        self.calibration = json.loads(Path(calibration).read_text()) if calibration else None
        self.points, self.paths, self.priorities = routes()
        self.action_space = gym.spaces.Discrete(6)
        self.observation_space = gym.spaces.Box(-1., 1., (DIM,), dtype=np.float32)

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        rng = self.np_random
        options = options or {}
        self.fixed_order = options.get('fixed_order', False)
        scene = options.get('scenario') or rng.choice(SCENES)
        if scene not in SCENES:
            raise ValueError(scene)
        train = options.get('randomize', False)
        self.priority = list(self.priorities)
        if train and rng.random() < .45:
            rng.shuffle(self.priority)
        if self.calibration:
            spread = self.calibration['max_relative_residual']
            self.speed = 1. / (self.calibration['seconds_per_metre'] *
                               rng.uniform(1.-spread, 1.+spread))
        else:
            self.speed = rng.uniform(.155, .20)
        self.node = 4
        self.xy = self.points[4]
        self.active = -1
        self.events = {}
        self.noise = {}
        affected = [int(rng.integers(4)) if train and rng.random() < .60 else 0]
        if scene == 'mixed':
            affected.append((affected[0]+1) % 4)
        for idx, i in enumerate(affected):
            kind = ('maintenance', 'crossing')[idx] if scene == 'mixed' else scene
            if kind == 'clear':
                continue
            duration, width, motion, extra = {
                'crossing': (4., .46, .49, 1.6),
                'maintenance': (58., 1.32, 0., None),
                'partial_block': (48., .58, 0., .35),
                'slow_crossing': (12., .46, .15, 1.1),
                'long_detour': (55., 1.1, 0., 1.35),
                'changing': (11., .46, .03, None),
            }[kind]
            factor = rng.uniform(.65, 1.45) if train else rng.uniform(.9, 1.1)
            self.events[i] = (duration*factor, width*rng.uniform(.85, 1.08),
                              motion/factor, None if extra is None else extra*rng.uniform(.7, 1.3),
                              kind == 'changing', rng.uniform(.55, .82))
            self.noise[i] = (rng.uniform(.55, 1.95), rng.uniform(.5, 1.), rng.uniform(0., .2),
                             rng.random() < .4) if train else (1., .90, .10, False)
        self.until = {}
        self.done_tasks = set()
        self.attempts = [0]*4
        self.cooldown = [0.]*4
        self.elapsed = self.distance = self.waited = self.wait_total = 0.
        self.switches = self.detours = self.steps = 0
        self.order = ''
        self.interventions = []
        self.deadline = 420.
        self.done = False
        return self.observe()

    def leg(self, target):
        if self.node == target:
            return 0., 0.
        _, length, cost = self.paths[self.node, target]
        if self.active < 0:
            return length, cost
        # At an interruption, approximate remaining distances by joining the
        # closest point of the precomputed path from the previous station.
        track = self.paths[self.node, target][0]
        delta = track - self.xy
        d2 = (delta*delta).sum(axis=1)
        j = d2.argmin()
        rem = length*(1.-j/(len(track)-1)) + math.sqrt(d2[j])
        return rem, cost*rem/length

    def observe(self):
        self.stations = []
        for i in range(4):
            _, cost = self.leg(i)
            self.stations.append(Station(i not in self.done_tasks and self.elapsed >= self.cooldown[i],
                                         math.dist(self.xy, self.points[i]), cost,
                                         self.priority[i], self.attempts[i]))
        event = None
        if self.active >= 0:
            _, width, motion, extra, changing, _ = self.events[self.active]
            if changing and self.waited >= 6:
                motion = .43
            distance, confidence, progress, late_plan = self.noise[self.active]
            if late_plan and not self.waited:
                extra = None
            event = Encounter(self.active, distance, width, motion, motion, confidence,
                              self.waited, extra, 0. if self.waited else progress, self.switches)
        x, self.mask = encode(self.stations, event)
        if self.fixed_order and event is not None:
            # The original fixed strategy waits indefinitely when Nav2 cannot bypass.
            self.mask[WAIT] = True
        if self.done:
            self.mask[:] = False
        return x, {'mask': self.mask.copy()}

    def travel(self, length, cost, continuing=False):
        self.distance += length
        if self.calibration:
            # Charge turning/settling once, including when an event splits a leg.
            self.elapsed += length/self.speed
            if not continuing:
                self.elapsed += self.calibration['seconds_per_leg']
        else:
            self.elapsed += max(length/self.speed, .82*cost) + 1.

    def arrive(self, i):
        self.done_tasks.add(i)
        self.order += 'ABCD'[i]
        self.xy = self.points[i]
        self.node, self.active = i, -1
        self.waited = 0.
        self.elapsed += self.calibration['verification_seconds'] if self.calibration else 1.5
        if len(self.done_tasks) < 4:
            earliest = min(self.cooldown[j] for j in range(4) if j not in self.done_tasks)
            self.elapsed = max(self.elapsed, earliest)

    def step(self, action):
        if self.done or not 0 <= action < 6 or not self.mask[action]:
            raise ValueError('masked action')
        start, old_distance = self.elapsed, self.distance
        before = set(self.done_tasks)
        a = self.active
        switching = a >= 0 and action >= 2
        if a >= 0:
            self.interventions.append(int(action))
        if action == WAIT:
            dt = min(WAIT_SECONDS, max(0., self.until[a]-self.elapsed))
            self.elapsed += dt
            self.wait_total += dt
            self.waited += dt
            if self.elapsed >= self.until[a] - 1e-6:
                self.travel(*self.leg(a), continuing=True)
                self.arrive(a)
        elif action == DETOUR:
            self.detours += 1
            rem, cost = self.leg(a)
            self.travel(rem + self.events[a][3], cost, continuing=True)
            self.elapsed += 2.
            self.arrive(a)
        else:
            if switching:
                self.attempts[a] += 1
                self.cooldown[a] = self.elapsed + 12.
                self.switches += 1
                self.elapsed += 1.5
            target = int(action)-2
            length, cost = self.leg(target)
            self.waited = 0.
            if target in self.events:
                duration, _, _, _, _, fraction = self.events[target]
                self.travel(length*fraction, cost*fraction)
                self.until.setdefault(target, self.elapsed + duration)
                if self.until[target] > self.elapsed:
                    path = self.paths[self.node, target][0]
                    self.xy = path[int(fraction*(len(path)-1))]
                    self.active = target
                else:
                    self.travel(length*(1.-fraction), cost*(1.-fraction), continuing=True)
                    self.arrive(target)
            else:
                self.travel(length, cost)
                self.arrive(target)
        self.steps += 1
        dt = self.elapsed-start
        completed = len(self.done_tasks) == 4
        truncated = (self.steps >= 80 or self.elapsed >= self.deadline) and not completed
        self.done = completed or truncated
        # All times are simulated seconds. Dense holding cost prioritizes urgent tasks.
        urgency = sum(p for j, p in enumerate(self.priority) if j not in before)
        reward = (100*len(self.done_tasks-before) + 200*completed - dt*(1.+.12*urgency)
                  - 2*(self.distance-old_distance) - 5*switching
                  - 20*(switching and self.attempts[a] > 1) - 100*truncated)
        x, info = self.observe()
        return x, reward/100., completed, truncated, dict(info, seconds=dt)
