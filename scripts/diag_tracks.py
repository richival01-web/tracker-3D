#!/usr/bin/env python3
"""Quick tracking diagnostics: tracks file of one scene vs the nuScenes GT.

Not the official evaluation (that is nuscenes.eval.tracking.evaluate): a
fast, readable breakdown to understand *why* the tracker fails, used for
debugging (G10) and tuning (G17). Per keyframe, published tracks are matched
to the GT boxes of the same class by 2D centre distance (gate in m), CLEAR-MOT
style: last frame's GT -> track pairs are kept while still within the gate,
the rest is assigned with the Hungarian algorithm. Reports recall by GT
speed, ID switches with their cause, unmatched (false) tracks, yaw errors.

Run inside the container, after `source install/setup.bash`:

    python3 scripts/diag_tracks.py --tracks results/scene-0103.jsonl --scene scene-0103

The tracks file is written by the tracker node (launch argument output_path).
"""

import argparse
import collections
import json
import math
import os

import numpy as np
from scipy.optimize import linear_sum_assignment

from nusc_tools.scene_loader import load_scene_keyframes, wrap_angle

SPEED_BUCKETS = [(0.0, 0.5, '<0.5'), (0.5, 2.0, '0.5-2'), (2.0, 4.0, '2-4'),
                 (4.0, math.inf, '>4')]


def match_frame(gts, tracks, last_id, gate):
    """Match the GT boxes and tracks of one class; returns (gt index, track index) pairs."""
    cost = np.array([[math.hypot(b.translation[0] - t['x'], b.translation[1] - t['y'])
                      for t in tracks] for b in gts])
    pairs, used_r, used_c = [], set(), set()
    # Keep the previous correspondence while it is still valid.
    for r, b in enumerate(gts):
        for c, t in enumerate(tracks):
            if (t['id'] == last_id.get(b.instance_token) and cost[r, c] <= gate
                    and c not in used_c):
                pairs.append((r, c))
                used_r.add(r)
                used_c.add(c)
                break
    # Hungarian on the rest (used rows/columns made unattractive).
    sub = cost.copy()
    sub[list(used_r), :] = 1e6
    sub[:, list(used_c)] = 1e6
    rows, cols = linear_sum_assignment(sub)
    pairs += [(r, c) for r, c in zip(rows, cols)
              if r not in used_r and c not in used_c and cost[r, c] <= gate]
    return pairs


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--tracks', required=True, help='tracks file (JSON Lines) of one scene')
    ap.add_argument('--scene', required=True, help='scene name, e.g. scene-0103')
    ap.add_argument('--gate', type=float, default=2.0, help='match distance in m')
    ap.add_argument('--version', default='v1.0-mini')
    ap.add_argument('--dataroot', default=os.environ.get('NUSC_ROOT', ''))
    ap.add_argument('--switches', action='store_true', help='list every ID switch')
    args = ap.parse_args()

    from nuscenes.nuscenes import NuScenes  # slow import, only when running
    nusc = NuScenes(version=args.version, dataroot=args.dataroot, verbose=False)
    keyframes = load_scene_keyframes(nusc, args.scene)
    with open(args.tracks) as f:
        frames = {fr['timestamp_us']: fr['tracks'] for fr in map(json.loads, f) if fr}

    n_gt = collections.Counter()           # GT boxes per instance
    n_hit = collections.Counter()          # matched GT boxes per instance
    speed = collections.defaultdict(float)  # max GT speed per instance
    history = collections.defaultdict(list)  # instance -> [frame, track id or None, class]
    last_id = {}
    n_tracks = n_false = n_missing = 0
    yaw_err = []

    for fi, kf in enumerate(keyframes):
        ts = round(kf.timestamp_s * 1e6)
        if ts not in frames:
            n_missing += 1
        tracks = frames.get(ts, [])
        n_tracks += len(tracks)
        for b in kf.boxes:
            n_gt[b.instance_token] += 1
            history[b.instance_token].append([fi, None, b.tracking_name])
            if not any(math.isnan(v) for v in b.velocity_xy):
                speed[b.instance_token] = max(speed[b.instance_token], math.hypot(*b.velocity_xy))
        matched = 0
        for cls in {b.tracking_name for b in kf.boxes}:
            gts = [b for b in kf.boxes if b.tracking_name == cls]
            trs = [t for t in tracks if t['class'] == cls]
            if not trs:
                continue
            for r, c in match_frame(gts, trs, last_id, args.gate):
                b, t = gts[r], trs[c]
                last_id[b.instance_token] = t['id']
                n_hit[b.instance_token] += 1
                history[b.instance_token][-1][1] = t['id']
                yaw_err.append(abs(wrap_angle(t['yaw'] - b.yaw)))
                matched += 1
        n_false += len(tracks) - matched

    print(f'{args.scene}: {len(keyframes)} keyframes, {n_missing} without a frame in the file')
    print(f'{"GT speed m/s":>12} {"objects":>8} {"GT boxes":>9} {"recall":>7} {"never":>6}')
    for lo, hi, name in SPEED_BUCKETS:
        insts = [i for i in n_gt if lo <= speed[i] < hi]
        tot = sum(n_gt[i] for i in insts)
        hit = sum(n_hit[i] for i in insts)
        never = sum(1 for i in insts if n_hit[i] == 0)
        print(f'{name:>12} {len(insts):>8} {tot:>9} {hit / max(tot, 1):>7.2f} {never:>6}')

    tot, hit = sum(n_gt.values()), sum(n_hit.values())
    print(f'recall {hit / max(tot, 1):.3f} ({hit}/{tot} GT boxes); published tracks '
          f'{n_tracks}, false {n_false} ({n_false / max(n_tracks, 1):.1%})')

    switches = []
    for inst, hist in history.items():
        seen = [(f, i) for f, i, _ in hist if i is not None]
        for (f0, i0), (f1, i1) in zip(seen, seen[1:]):
            if i0 != i1:
                present = sum(1 for f, _, _ in hist if f0 < f < f1)
                absent = f1 - f0 - 1 - present
                switches.append((hist[0][2], speed[inst], f0, i0, f1, i1, present, absent))
    occluded = sum(1 for s in switches if s[7] > 0)
    print(f'ID switches {len(switches)} ({occluded} after the object was absent from '
          f'the GT, i.e. occluded; {len(switches) - occluded} with the object visible)')
    if args.switches:
        for cls, v, f0, i0, f1, i1, present, absent in switches:
            print(f'  {cls:>10} {v:4.1f} m/s  frame {f0} id {i0} -> frame {f1} id {i1}  '
                  f'(in between: {present} unmatched, {absent} absent from GT)')
    if yaw_err:
        e = np.array(yaw_err)
        print(f'yaw error: median {np.median(e):.3f} rad, flipped (> pi/2) '
              f'{np.mean(e > math.pi / 2):.1%}')


if __name__ == '__main__':
    main()
