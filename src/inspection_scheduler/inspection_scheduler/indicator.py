"""Simulator-time LED policy, independent of scheduling and graphics APIs."""

WHITE = (0.9, 0.95, 1.0)
GREEN = (0.03, 0.96, 0.35)
BLUE = (0.04, 0.35, 1.0)
PURPLE = (0.64, 0.05, 1.0)
AMBER = (1.0, 0.64, 0.0)
RED = (1.0, 0.02, 0.01)
DIM = (0.01, 0.09, 0.035)


class Indicator:
    def __init__(self):
        self.check_until = self.switch_until = 0.0

    def event(self, event, now):
        # QR replies can arrive between two display updates.
        if event == 'at_station':
            self.check_until = now + 0.6
        elif event in ('suspend', 'retry'):
            self.switch_until = now + 1.2

    def color(self, now, state, task, checking, finished, complete, sensor_hold=False):
        if sensor_hold:
            return RED
        if finished:
            if not complete:
                return RED
            return GREEN if int(2 * now) % 2 == 0 else DIM
        if checking or now < self.check_until:
            return PURPLE
        if now < self.switch_until:
            return BLUE
        if task is None:
            return WHITE
        if state is not None and state.task_id == task.task_id:
            if state.sustained_block:
                return RED
            if state.phase == 'BLOCKED':
                return AMBER
        return GREEN
