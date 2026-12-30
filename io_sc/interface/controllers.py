"""Frozen shared-control methods. Geometry in m, motions in units of 120 mm/s.

The caller owns timing and execution. The public API deliberately has no slot
for a target index, success signal, simulator user or other scoring information.
"""
from pathlib import Path
import sys

import numpy as np
import torch

# V4 is a script tree using absolute imports of task, policy and base.*.
# Restore the search path after import, and fail if a caller loaded another
# release of one of these modules (e.g. from the parent directory).
V4 = Path(__file__).resolve().parents[1] / 'v4'
sys.path.insert(0, str(V4))
try:
    import agent
    import task
    import policy
finally:
    sys.path.pop(0)

for _module in (agent, task, policy, agent.direct, agent.old):
    if V4 not in Path(_module.__file__).resolve().parents:
        raise ImportError('Non-v4 module already loaded: ' + str(_module.__file__))

METHODS = ('dc', 'lb', 'oh', 'io')
CHECKPOINTS = {'oh': 'oh', 'io': 'cancel'}
MAX_BLEND = 0.5


def _load_live(method, seed):
    name = CHECKPOINTS[method]
    path = V4 / 'runs' / f'{name}_{seed:02d}.pt'
    with torch.random.fork_rng(devices=[]):
        if method == 'oh':
            # agent.Model('oh') opens a CWD-relative training pre-checkpoint.
            # The final checkpoint already contains the complete head + actor.
            net = torch.nn.Module()
            net.name = 'oh'
            net.head = agent.direct.head_net()
            net.actor = agent.direct.actor_net()
        else:
            net = agent.Model(agent.FOLLOW[name])
        net.load_state_dict(torch.load(path, map_location='cpu', weights_only=True),
                            strict=True)
    return agent.Live(net.requires_grad_(False).eval())


def _vector(value, name, shape=(2,)):
    a = np.asarray(value, dtype=float)
    if a.shape != shape or not np.isfinite(a).all():
        raise ValueError(f'{name} must be finite with shape {shape}')
    return a


class Controller:
    """One live instance per trial. Call reset() at each new task or grasp."""

    def __init__(self, method, seed=0):
        if method not in METHODS:
            raise ValueError(f'Unknown method: {method}')
        if not isinstance(seed, (int, np.integer)) or not 0 <= seed < agent.N:
            raise ValueError('Invalid v4 checkpoint seed')
        self.method = method
        self.seed = int(seed)
        self._bc = policy.Policy(V4 / 'runs/bc.pt') if method != 'dc' else None
        self._live = _load_live(method, self.seed) if method in CHECKPOINTS else None
        self.reset()

    def reset(self):
        self._returning = None
        self.belief = np.full(3, 1.0 / 3)
        self.alpha = 0.0 if self.method == 'lb' else None
        if self._live is not None:
            self._live.reset()

    def step(self, p, h, goals, obstacle, start, t, returning=False):
        """Advance one active 100 ms decision, independent of current directory.

        t counts previous active decisions in this leg. For a return pass the
        public placement point repeated three times. Duplicate slots identify
        one destination, not three competing targets.
        """
        p = _vector(p, 'p')
        h = _vector(h, 'h')
        goals = _vector(goals, 'goals', (3, 2))
        obstacle = _vector(obstacle, 'obstacle')
        start = _vector(start, 'start')
        if not isinstance(t, (int, np.integer)) or t < 0:
            raise ValueError('t must count active decisions from zero')
        if task.norm(h) > 1.000001:
            raise ValueError('h must be a normalized velocity in the unit disk')
        if returning and not np.all(goals == goals[0]):
            raise ValueError('Return requires three copies of one public destination')
        if self._returning != returning:
            self.reset()
            self._returning = returning
        # No inference or memory update on a pause, including in the Oh actor
        # which otherwise produces a nonzero command for some zero-input states.
        if task.norm(h) <= 1.e-8:
            if self.method == 'lb':
                self.alpha = 0.0
            return np.zeros(2)

        if returning:
            # Rotate about workspace centre to retain the learned +Y approach.
            p, goals, obstacle, start = (0.5 - v for v in (p, goals, obstacle, start))
            h = -h

        if self.method == 'dc':
            # Diagnostic posterior only, independent of the executed command.
            self.belief = task.posterior(start, p + h * policy.STEP * 3, goals, t + 3)
            command = h.copy()
        else:
            sub = task.approaches(self._bc, p, goals, obstacle)
            state, b = task.observe(p, goals, obstacle, h, sub, start, t)
            if self.method == 'lb':
                self.belief = b
                confidence = 1.0 if returning else float(b.max())
                self.alpha = float(MAX_BLEND * np.clip((3 * confidence - 1) / 2, 0, 1))
                command = (1 - self.alpha) * h + self.alpha * sub[np.argmax(b)]
            else:
                command = self._live(state)
                self.belief = self._live.pred[-1].copy()
                # These two lists are training logs. Only trace is recurrent.
                self._live.pred.clear()
                self._live.obs.clear()

        if not (np.isfinite(command).all() and np.isfinite(self.belief).all()):
            raise FloatingPointError('Nonfinite policy output')
        return task.cap(-command if returning else command)
