"""Shared state representation and CPU-only inference. No ROS or Torch imports."""
from dataclasses import dataclass
import math
import numpy as np

STATIONS = ('A', 'B', 'C', 'D')
ACTIONS = ('WAIT', 'DETOUR') + STATIONS
DIM = 36
VERSION = 1
WAIT, DETOUR = 0, 1
WAIT_SECONDS = 2.0
MAX_WAIT = 20.0


@dataclass(frozen=True)
class Station:
    available: bool
    distance: float
    cost: float
    priority: float
    attempts: int = 0


@dataclass(frozen=True)
class Encounter:
    active: int  # zero-based station index
    distance: float
    width: float
    speed: float
    lateral: float
    confidence: float
    waited: float
    detour: float | None  # additional path in m, None if unverified
    progress: float
    switches: int


def encode(stations, event=None, blocked_routes=()):
    """No future clearance times, simulator state, scenario names or object IDs."""
    if len(stations) != 4:
        raise ValueError('expected A through D')
    values = np.zeros(DIM, dtype=np.float32)
    mask = np.zeros(6, dtype=bool)
    active = event.active if event else -1
    for i, station in enumerate(stations):
        mask[i + 2] = station.available and i != active
        values[16 + 5*i:21 + 5*i] = (
            mask[i + 2], station.distance / 12., station.cost / 90.,
            station.priority / 3., station.attempts / 5.)
    if event:
        if not 0 <= active < 4:
            raise ValueError('unknown current station')
        mask[DETOUR] = event.detour is not None and math.isfinite(event.detour)
        for station in blocked_routes:
            mask[STATIONS.index(station)+2] = False
        # With no executable alternative, stop and recheck even after the wait limit.
        mask[WAIT] = event.waited < MAX_WAIT or not mask[1:].any()
        values[:12] = (1., event.distance / 2.5, event.width / 1.5,
                       event.speed, event.lateral, event.confidence,
                       event.waited / MAX_WAIT, mask[DETOUR],
                       (event.detour or 0.) / 6., event.progress / .2,
                       event.switches / 5., stations[active].priority / 3.)
        values[12 + active] = 1.
    if not np.isfinite(values).all():
        raise ValueError('nonfinite observation')
    return np.clip(values, -1., 1.), mask


class Policy:
    """Dueling network exported as named float32 tensors without pickle."""
    def __init__(self, path):
        shapes = {'body.0': (128, DIM), 'body.2': (64, 128),
                  'value': (1, 64), 'advantage': (6, 64)}
        self.layers = {}
        with np.load(path, allow_pickle=False) as data:
            if int(data['version'].item()) != VERSION or tuple(data['actions']) != ACTIONS:
                raise ValueError('incompatible policy schema')
            for name, (out_dim, in_dim) in shapes.items():
                w, b = data[name+'.weight'], data[name+'.bias']
                if (w.shape != (out_dim, in_dim) or b.shape != (out_dim,)
                        or w.dtype != np.float32 or b.dtype != np.float32
                        or not np.isfinite(w).all() or not np.isfinite(b).all()):
                    raise ValueError('invalid layer ' + name)
                self.layers[name] = w, b

    def q(self, x):
        def layer(name, a):
            w, b = self.layers[name]
            return np.einsum('...j,ij->...i', a, w) + b

        hidden = np.maximum(0, layer('body.0', x))
        hidden = np.maximum(0, layer('body.2', hidden))
        adv = layer('advantage', hidden)
        q = layer('value', hidden) + adv - adv.mean(axis=-1, keepdims=True)
        if not np.isfinite(q).all():
            raise ValueError('invalid prediction')
        return q

    def choose(self, x, mask):
        if not mask.any():
            raise ValueError('no executable action')
        q = self.q(x)
        return int(np.argmax(np.where(mask, q, -np.inf))), q
