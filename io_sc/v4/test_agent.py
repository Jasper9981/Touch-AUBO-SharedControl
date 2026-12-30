"""Offline unit checks for the paired experiment. No training runs or writes.

From v4: ./run -B -m unittest -v test_agent
"""
from collections import Counter
from types import SimpleNamespace
import csv
import unittest
from unittest.mock import patch
import numpy as np
from numpy.testing import assert_allclose
import torch

import agent as ag
from task import retrospective, episode, scene
from policy import Policy


def observations(n=11):
    """Three distinct goal suggestions, alternating human directions and speeds."""
    rng = np.random.default_rng(548)
    a = rng.uniform(-np.pi, np.pi, (n, 4))
    vectors = np.stack([np.cos(a), np.sin(a)], axis=-1)
    human = vectors[:, 3] * rng.uniform(.1, 1., (n, 1))
    return np.hstack((vectors[:, :3].reshape(n, 6), rng.dirichlet([1, 1, 1], n),
                      rng.uniform(-.9, .9, (n, 2)), rng.uniform(.01, .9, (n, 4)), human)).astype('f')


def store_short(trainer, goal=2, n=5):
    s = observations()[:n]
    trainer.live.reset()
    for state in s:
        trainer.live(state)
    # Commands with a lateral component, deliberately different from the policy.
    cmds = np.stack((-s[:, -1], s[:, -2]), axis=1)
    agree, _ = retrospective(s, cmds, goal)
    ep = dict(state=s, cmd=cmds, env=np.arange(n, dtype='f'), agree=agree)
    trainer.store(ep, goal)
    return ep


class AgentChecks(unittest.TestCase):
    def setUp(self):
        torch.manual_seed(57)

    def test_history_is_prefix_only_and_reset(self):
        live = ag.Live(ag.Model('joint2'))
        states = observations()
        first_pass = np.array([live(s) for s in states])
        prefix = np.array(live.obs[:4])
        live.reset()
        self.assertIsNone(live.trace)
        self.assertFalse(live.pred or live.obs)
        second_pass = np.array([live(s) for s in states[:4]])
        assert_allclose(first_pass[:4], second_pass, atol=1e-7)
        assert_allclose(prefix, live.obs, atol=1e-7)
        fast = slow = None
        for i, (s, x) in enumerate(zip(states, prefix)):
            candidates, h = s[:6].reshape(3, 2), s[-2:]
            now = np.column_stack((np.linalg.norm(candidates-h, axis=1), candidates@h, s[6:9]))
            fast = now if fast is None else .6*fast + .4*now
            slow = now if slow is None else .94*slow + .06*now
            expected = np.column_stack((now, s[11:14], fast[:, 0], slow))
            assert_allclose(x[:24].reshape(3, 8), expected, atol=2e-7)
            self.assertAlmostEqual(float(x[34]), np.linalg.norm(h-states[max(i-1, 0), -2:]), 6)
            assert_allclose(x[-3:], s[6:9])

    @torch.no_grad()
    def test_torch_matches_numpy_in_world_coordinates(self):
        s = observations(25)
        for name in ag.ARMS:
            with self.subTest(name=name):
                net = ag.Model(name)
                if name not in ag.LEGACY:
                    # Exercise both actor coefficients and saturation, not just the initial mixture.
                    net.actor[-1].weight.normal_(0, .3)
                    net.actor[-1].bias.copy_(torch.tensor([1.5, -.55]))
                live = ag.Live(net)
                cmds = np.array([live(row) for row in s])
                x, _ = live.stored(dict(state=s, cmd=cmds))
                _, act, basis, logits = net(torch.tensor(x))
                if name in ('local', 'td3'):
                    _, mat = ag.old.encode(s, net.head(torch.tensor(s[:, :15])).numpy())
                    basis = torch.tensor(mat)
                if basis is not None:
                    act = torch.einsum('bij,bi->bj', basis, act)
                assert_allclose(act.numpy(), cmds, atol=5e-6)
                p = s[:, 6:9] if logits is None else logits.softmax(1).numpy()
                assert_allclose(p, live.pred, atol=5e-7)
                self.assertLessEqual(np.linalg.norm(cmds, axis=1).max(), 1.000001)

    def test_candidates_are_exchangeable_and_bypass_is_real(self):
        order = [2, 0, 1]
        for name in ('prior2', 'sup2', 'joint2'):
            net = ag.Model(name)
            a, b, mixture = ag.Live(net), ag.Live(net), ag.Live(net, mixture_only=True)
            for s in observations():
                p = s.copy()
                p[:6] = s[:6].reshape(3, 2)[order].ravel()
                for k in (6, 11):
                    p[k:k+3] = s[k:k+3][order]
                cmd = a(s)
                assert_allclose(cmd, b(p), atol=1e-6)
                assert_allclose(b.pred[-1], a.pred[-1][order], atol=1e-6)
                assert_allclose(mixture(s), a.pred[-1]@s[:6].reshape(3, 2), atol=1e-6)
                assert_allclose(cmd, a.pred[-1]@s[:6].reshape(3, 2), atol=1e-6)

    def test_zero_input_stops_at_the_environment_boundary(self):
        pause = observations()[0]
        pause[-2:] = 0.
        for mix in (True, False):
            live = ag.Live(ag.Model('joint2'), mixture_only=mix)
            assert_allclose(live(pause), 0.)
            self.assertEqual(len(live.obs), 1)
            self.assertEqual(len(live.pred), 1)
        for name in ('oh', 'local', 'joint2'):
            with patch('task.simulate_user', return_value=np.zeros(2)):
                ep = episode(Policy(), scene(810), 'straight', ag.Live(ag.Model(name)))
            assert_allclose(ep['cmd'], 0.)
            assert_allclose(np.diff(ep['p'], axis=0), 0.)

    def test_replay_coordinates_hindsight_label_and_done(self):
        for name in ('oh', 'local', 'joint2'):
            t = ag.Train(name, 0)
            ep = store_short(t, goal=2)
            store_short(t, goal=0, n=1)
            x, act, r, goal, discount, nxt = t.data[:6].split([t.dim, 2, 2, 1, 1, t.dim], 1)
            assert_allclose(goal[:, 0], [2]*5 + [0])
            assert_allclose(discount[:, 0], [ag.GAMMA]*4 + [0, 0])
            assert_allclose(r[:5], np.column_stack((ep['env'], ep['agree']))/10)
            assert_allclose(nxt[:4], x[1:5])
            assert_allclose(nxt[4], x[4])
            assert_allclose(nxt[5], x[5])
            if name == 'local':
                s = ep['state']
                z, mat = ag.old.encode(s, t.net.head(torch.tensor(s[:, :15])).detach().numpy())
                assert_allclose(x[:5], z, atol=2e-6)
                assert_allclose(act[:5], np.einsum('nij,nj->ni', mat, ep['cmd']), atol=2e-6)
            else:
                assert_allclose(act[:5], ep['cmd'])
            if name == 'joint2':
                # Neither the terminal label nor a previous episode can alter actor input.
                assert_allclose(x[0], x[5])
                assert_allclose(x[:5, 24:30], ep['state'][:, :6])
                _, _, frame, _ = t.net(x[:5])
                rotated = ag.rotate(frame, act[:5])
                world = torch.einsum('bij,bi->bj', frame, rotated)
                assert_allclose(world.detach(), ep['cmd'], atol=2e-6)

    def test_previous_action_reprojected_by_current_estimate(self):
        t = ag.Train('joint2', 4)
        s = observations(1)
        s[0, :6] = [0, 1, 0, -1, 1, 0]
        s[0, 6:9] = [.15, .80, .05]
        s[0, -2:] = [1, 0]
        # Replace only the scoring function to make the change of axis sign exact.
        t.net.infer = torch.nn.Sequential(torch.nn.Linear(8, 1))
        with torch.no_grad():
            t.net.infer[0].weight.zero_()
            t.net.infer[0].weight[0, 2] = 40.
        t.live = ag.Live(t.net)
        self.assertLess(t.live(s[0])[1], -.99)
        t.store(dict(state=s, cmd=np.array([[.2, .7]]), env=[0.], agree=[-.5]), 0)
        with torch.no_grad():
            t.net.infer[0].weight[0, 2] = -40.
        # Negative scores now prefer the third candidate, with a small positive lateral component.
        submitted = []
        t.value.register_forward_pre_hook(lambda m, args: submitted.append(args[1]))
        t.step()
        assert_allclose(t.data[0, t.dim:t.dim+2], [.2, .7])
        assert_allclose(submitted[0][0].detach(), [.2, .7])

    def test_only_joint_intent_head_receives_policy_gradient(self):
        for name, aux, change in [('sup', 0., False), ('sup2', .1, True),
                                  ('joint', 0., True), ('joint2', 0., True)]:
            with self.subTest(name=name):
                t = ag.Train(name, 3)
                store_short(t)
                prev = [p.detach().clone() for p in t.net.infer.parameters()]
                with patch.object(ag, 'AUX', aux):
                    t.step()
                changed = any(not torch.equal(a, b) for a, b in zip(prev, t.net.infer.parameters()))
                self.assertEqual(changed, change)
                self.assertTrue(all(p.grad is None for obj in (t.target, t.future) for p in obj.parameters()))

    def test_critic_targets_actor_gradients_and_td3_delay(self):
        # Constant future Qs make independent targets, clipped double Q and scalar sum distinguishable.
        for name in ('prior', 'joint2', 'td3'):
            with self.subTest(name=name):
                t = ag.Train(name, 1)
                store_short(t)
                values = [.6, -.4] if name != 'prior' else [.6]
                self.assertEqual(len(t.value.qs), len(values))
                if len(values) == 2:
                    self.assertFalse(set(t.value.qs[0].parameters()) & set(t.value.qs[1].parameters()))
                with torch.no_grad():
                    for net in (t.value, t.future):
                        for p in net.parameters():
                            p.zero_()
                    for q, v in zip(t.future.qs, values):
                        q[-1].bias.fill_(v)
                    t.size = 1
                    t.data[0, t.dim+2:t.dim+4] = torch.tensor([.7, -.2])
                future_acts, preds = [], []
                t.future.register_forward_pre_hook(lambda m, args: future_acts.append(args[1]))
                def keep_output(m, args, out):
                    out.retain_grad()
                    preds.append(out)
                t.value.register_forward_hook(keep_output)
                with patch('torch.randn_like', side_effect=lambda x: torch.full_like(x, 10.)):
                    t.step()
                expected = {'prior': [.5 + .6*ag.GAMMA],
                            'joint2': [.7 + .6*ag.GAMMA, -.2 - .4*ag.GAMMA],
                            'td3': [.5 - .4*ag.GAMMA]*2}[name]
                assert_allclose(preds[0].grad.sum(0), -2*np.array(expected), atol=2e-6)
                if name == 'td3':
                    self.assertEqual(len(preds), 1)
                    self.assertFalse(t.opt.state)
                    nxt = t.data[:1, -t.dim:]
                    _, u, _, _ = t.target(nxt)
                    shifted = u[0].numpy()+.5
                    assert_allclose(future_acts[0][0], shifted/max(1., np.linalg.norm(shifted)), atol=2e-6)
                    t.step()
                weights = {'td3': [-1., 0.], 'prior': [-1.], 'joint2': [-1., -1.]}[name]
                assert_allclose(preds[-1].grad.sum(0), weights)
                self.assertTrue(t.opt.state)

    def test_completed_logs_are_paired(self):
        logs = 0
        for seed in range(ag.N):
            rng = np.random.default_rng(87110+seed)
            users = rng.permutation(np.tile(ag.USERS, ag.T//4))
            for arm in ag.TRAIN_ARMS:
                path = ag.RUN/f'{arm}_{seed:02d}.csv'
                if not path.exists():
                    continue
                with path.open(encoding='utf-8-sig') as f:
                    rows = list(csv.DictReader(f))
                self.assertEqual(Counter(r['user'] for r in rows), {u: 50 for u in ag.USERS})
                self.assertEqual([r['user'] for r in rows], list(users))
                self.assertEqual([int(r['scene']) for r in rows], list(range(1100001+500*seed,1100201+500*seed)))
                self.assertEqual([int(r['updates']) for r in rows], [max(0, i-9)*48 for i in range(200)])
                logs += 1
        if not logs:
            self.skipTest('No completed training logs yet.')

    def test_training_schedule_pairs_exploration_without_training(self):
        class CounterOnly:
            def __init__(self, name, seed):
                self.net = SimpleNamespace(state_dict=lambda: {})
                self.live = SimpleNamespace(reset=lambda: None)
                self.size = self.updates = 0

            def store(self, ep, goal):
                self.size += 1

            def step(self):
                self.updates += 1

        def record(bc, s, user, actor, noise):
            trace.append((s.seed, user, noise.tobytes()))
            return {}

        with patch.object(ag, 'Train', CounterOnly), patch.object(ag, 'Policy', return_value=None), \
                patch.object(ag, 'episode', record), patch.object(ag, 'describe', return_value={}), \
                patch.object(ag, 'write'), patch.object(torch, 'save'), patch('builtins.print'):
            trace = []
            ag.train('oh', 1)
            reference = trace
            self.assertEqual(len(reference), 200)
            for method in ag.TRAIN_ARMS[1:]:
                trace = []
                ag.train(method, 1)
                self.assertEqual(trace, reference)


if __name__ == '__main__':
    unittest.main()
