"""Ordered Gazebo triggers, independent of the scheduler's choice of action."""
import math


class ScenarioSequence:
    def __init__(self, steps, models):
        self.steps = steps
        self.models = models
        self.index = 0
        self.task = None
        for step in steps:
            if (step['name'] not in models or not step['task']
                    or not all(math.isfinite(step[k]) and step[k] > 0 for k in ('near', 'duration'))):
                raise ValueError(f'invalid scenario step: {step}')

    @property
    def current(self):
        return self.steps[self.index] if self.index < len(self.steps) else None

    def on_event(self, event, task):
        if event == 'send_goal':
            self.task = task
        elif event in ('suspend', 'retry', 'fail', 'at_station', 'arrive', 'recovered', 'run_end'):
            self.task = None

    def ready(self, position):
        step = self.current
        if not step or self.task != step['task'] or position is None:
            return False
        model = self.models[step['name']]
        point = model['position']
        if 'destination' in model:
            point = [(a+b)/2 for a, b in zip(point, model['destination'])]
        return math.dist(position, point[:2]) <= step['near']

    def cleared(self, name):
        if self.current and name == self.current['name']:
            self.index += 1
