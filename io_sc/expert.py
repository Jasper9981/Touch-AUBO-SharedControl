"""Generate geometric RRT/Gauss–Newton demonstrations in the 0.5 m task plane."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent


def verify(z, count):
    """Check all segments, including between the discrete support points."""
    p, g, obs, a, ids = (z[key] for key in ('p', 'g', 'obs', 'a', 'traj'))
    if any(x.shape != (len(ids), 2) or not np.isfinite(x).all() for x in (p, g, obs, a)):
        raise ValueError('Invalid array shape or values')
    begin = np.r_[0, np.flatnonzero(np.diff(ids)) + 1]
    end = np.r_[begin[1:], len(ids)] - 1
    if not np.array_equal(ids[begin], np.arange(count)):
        raise ValueError('Missing or interleaved trajectory')
    if not (np.all((obs >= [.189999, .179999]) & (obs <= [.310001, .300001]))
            and np.all(np.abs(g[:, 0] - .085 - .165 * (ids % 3)) <= .015001)
            and np.all(np.abs(g[:, 1] - .455) <= .015001)):
        raise ValueError('Unexpected obstacle or goal')
    same = ids[:-1] == ids[1:]
    if any(np.any(x[1:][same] != x[:-1][same]) for x in (g, obs)):
        raise ValueError('Geometry changed within a trajectory')
    nxt = p + a
    if not (np.all((p >= 0) & (p <= .5)) and np.all((nxt >= 0) & (nxt <= .5))):
        raise ValueError('Outside workspace')
    discontinuity = np.max(np.abs((nxt[:-1] - p[1:])[same]), initial=0)
    goal_error = np.max(np.linalg.norm(nxt[end] - g[end], axis=1))
    if max(discontinuity, goal_error) > 1e-6:
        raise ValueError('Broken path or missing goal')
    step = np.linalg.norm(a, axis=1)
    if step.min() <= 0 or step.max() > .012001:
        raise ValueError('Step outside bounds')
    rel = obs - p
    fraction = np.sum(rel * a, axis=1) / np.sum(a * a, axis=1)
    dist = np.linalg.norm(rel - np.clip(fraction, 0, 1)[:, None] * a, axis=1)
    if dist.min() < .065 - 1e-6:
        raise ValueError('Clearance violation')
    h = hashlib.sha256()
    for x in (p, g, obs, a, ids):
        h.update(x.tobytes())
    return dict(trajectories=int(count), steps=len(ids),
                steps_per_path=[int(np.min(end-begin+1)), len(ids)/count, int(np.max(end-begin+1))],
                max_step_m=float(step.max()), max_final_error_m=float(goal_error),
                max_coordinate_discontinuity_m=float(discontinuity),
                min_clearance_to_50mm_disk_m=float(dist.min() - .05),
                array_sha256=h.hexdigest())


def generate(count, seed, output):
    if not 1 <= count <= 1000000 or not 0 <= seed <= 2**32-1:
        raise ValueError('Expected count 1..1000000 and unsigned 32-bit seed')
    output = Path(output)
    if output.suffix != '.npz':
        raise ValueError('Output must end in .npz')
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as tmp:
        tmp = Path(tmp)
        exe, raw = tmp/'rrt', tmp/'paths.bin'
        subprocess.run(['g++', '-O3', '-std=c++17', '-I/usr/include/eigen3',
                        str(HERE/'expert_rrt.cpp'), '-o', str(exe)], check=True)
        stats = json.loads(subprocess.check_output([str(exe), str(count), str(seed), str(raw)]))
        rows = np.fromfile(raw, dtype=np.float64).reshape(-1, 9)
        p, g, obs, a = np.split(rows[:, :8], 4, axis=1)
        data = dict(p=p.astype('f'), g=g.astype('f'), obs=obs.astype('f'),
                    a=a.astype('f'), traj=rows[:, 8].astype(np.int32))
        stats.update(seed=seed, **verify(data, count))
        np.savez_compressed(tmp/'expert.npz', **data)
        (tmp/'expert.npz').replace(output)
        output.with_suffix('.json').write_text(json.dumps(stats, indent=2)+'\n')
    return stats


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--count', type=int, default=24000)
    cli.add_argument('--seed', type=int, default=2021)
    cli.add_argument('--output', type=Path, default=HERE/'data'/'expert.npz')
    args = cli.parse_args()
    print(json.dumps(generate(args.count, args.seed, args.output), indent=2))
