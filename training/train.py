"""Train a masked semi-Markov Q policy and export an inference-only checkpoint."""
import argparse
import csv
from copy import deepcopy
import random
import time

import numpy as np
import torch
from torch import nn

from inspection_env import InspectionEnv, ROOT, SCENES
from inspection_scheduler.dqn_policy import ACTIONS, DIM, VERSION, Policy


class Network(nn.Module):
    def __init__(self, dueling=True):
        super().__init__()
        self.body = nn.Sequential(nn.Linear(DIM, 128), nn.ReLU(), nn.Linear(128, 64), nn.ReLU())
        self.value = nn.Linear(64, 1) if dueling else None
        self.advantage = nn.Linear(64, 6)

    def forward(self, x):
        h = self.body(x)
        a = self.advantage(h)
        if self.value is None:
            return a
        return self.value(h) + a - a.mean(-1, keepdim=True)


class Replay:
    def __init__(self, size=50000):
        self.rows = np.empty((size, DIM*2+9), dtype=np.float32)
        self.count = 0

    def add(self, x, a, reward, discount, x2, mask):
        row = self.rows[self.count % len(self.rows)]
        row[:DIM], row[DIM:DIM+3] = x, (a, reward, discount)
        row[DIM+3:-6], row[-6:] = x2, mask
        self.count += 1

    def sample(self, n):
        idx = np.random.randint(min(len(self.rows), self.count), size=n)
        return torch.from_numpy(self.rows[idx])


def update(batch, online, target, optimizer, double):
    x, a, reward, discount, x2, mask = torch.split(batch, [DIM, 1, 1, 1, DIM, 6], dim=1)
    q = online(x).gather(1, a.long())
    with torch.no_grad():
        next_q = target(x2)
        selector = online(x2) if double else next_q
        best = selector.masked_fill(~mask.bool(), -torch.inf).argmax(1, keepdim=True)
        # Terminal and time-limit transitions have zero bootstrap weight.
        y = reward + discount * next_q.gather(1, best)
    loss = nn.functional.smooth_l1_loss(q, y)
    optimizer.zero_grad(set_to_none=True)
    loss.backward()
    nn.utils.clip_grad_norm_(online.parameters(), 5.)
    optimizer.step()
    return loss.item()


@torch.no_grad()
def episode(env, net, seed, scene):
    x, info = env.reset(seed=seed, options={'scenario': scene})
    total = 0.
    while not env.done:
        q = net(torch.from_numpy(x)).numpy()
        a = int(np.where(info['mask'], q, -np.inf).argmax())
        x, reward, _, _, info = env.step(a)
        total += reward
    return [total, env.elapsed, len(env.done_tasks)/4, env.switches, env.detours]


def train(args):
    torch.set_num_threads(1)
    torch.manual_seed(args.seed)
    random.seed(args.seed)
    np.random.seed(args.seed)
    out = args.output or ROOT/'results/dqn'/args.variant
    out.mkdir(exist_ok=True, parents=True)
    online = Network(args.variant == 'dueling')
    target = deepcopy(online)
    opt = torch.optim.Adam(online.parameters(), lr=.0005)
    replay = Replay()
    env = InspectionEnv(args.calibration)
    test_env = InspectionEnv(args.calibration)
    best_score = -np.inf
    t0 = time.monotonic()
    losses, returns = [], []
    with (out/'learning.csv').open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['episode', 'loss', 'train_return', 'valid_return', 'seconds',
                         'completion', 'switches', 'detours'])
        for ep in range(1, args.episodes+1):
            x, info = env.reset(seed=args.seed+ep, options={'randomize': True})
            epsilon = max(.05, 1.-ep/(args.episodes*.8))
            ret = 0.
            while not env.done:
                if random.random() < epsilon:
                    a = int(random.choice(np.flatnonzero(info['mask'])))
                else:
                    with torch.no_grad():
                        q = online(torch.from_numpy(x)).numpy()
                    a = int(np.where(info['mask'], q, -np.inf).argmax())
                x2, r, term, trunc, info = env.step(a)
                ret += r
                discount = 0. if term or trunc else .99**info['seconds']
                replay.add(x, a, r, discount, x2, info['mask'])
                x = x2
                if replay.count >= 512:
                    losses.append(update(replay.sample(64), online, target, opt,
                                         args.variant != 'vanilla'))
                if replay.count % 500 == 0:
                    target.load_state_dict(online.state_dict())
            returns.append(ret)
            if ep % 200 == 0 or ep == args.episodes:
                stats = np.mean([episode(test_env, online, 1000000+i, scene)
                                 for i in range(6) for scene in SCENES], axis=0)
                writer.writerow([ep]+[round(float(v), 6) for v in
                                      (np.mean(losses) if losses else 0., np.mean(returns), *stats)])
                losses.clear()
                returns.clear()
                f.flush()
                if stats[0] > best_score:
                    best_score, best = stats[0], deepcopy(online)
                    best_epoch = ep
                print(ep, stats.round(3), 'seconds', round(time.monotonic()-t0), flush=True)

    print('selected validation epoch', best_epoch, flush=True)
    tensors = {name: t.detach().numpy() for name, t in best.state_dict().items()}
    file = out/'weights.npz'
    np.savez_compressed(file, **tensors, version=VERSION, actions=ACTIONS, epoch=best_epoch,
                        seed=args.seed, episodes=args.episodes)
    if args.variant == 'dueling':
        x = np.random.randn(128, DIM).astype(np.float32)
        np.testing.assert_allclose(Policy(file).q(x), best(torch.from_numpy(x)).detach().numpy(),
                                   atol=1e-5, rtol=1e-5)
    with (out/'heldout.csv').open('w', newline='') as f:
        w = csv.writer(f, lineterminator='\n')
        w.writerow(['scene', 'return', 'seconds', 'completion', 'switches', 'detours'])
        for scene in SCENES:
            stats = np.mean([episode(test_env, best, 2000000+i, scene) for i in range(50)], axis=0)
            w.writerow([scene]+[round(float(v), 5) for v in stats])


if __name__ == '__main__':
    from pathlib import Path
    parser = argparse.ArgumentParser()
    parser.add_argument('--seed', type=int, default=412)
    parser.add_argument('--episodes', type=int, default=10000)
    parser.add_argument('--variant', choices=['dueling', 'double', 'vanilla'], default='dueling')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--calibration', type=Path)
    train(parser.parse_args())
