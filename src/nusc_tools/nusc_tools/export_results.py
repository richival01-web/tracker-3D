"""Convert tracker output files into a nuScenes tracking results.json.

The tracker node (parameter output_path) writes one JSON line per frame
with the full state of the published tracks (see tracker_ros
frame_to_json_line). One file per scene run; this script maps timestamps to
sample tokens, converts each track to the submission format and merges the
scenes:

    export_results --tracks results/scene-0103.jsonl results/scene-0916.jsonl \\
        --eval-set mini_val --out results/results.json

The devkit evaluation requires an entry for every sample of the evaluated
split: samples without tracks get an empty list.
"""

import argparse
import json
import os
import sys
from typing import Dict, Iterable, List, Tuple

from nusc_tools.scene_loader import quat_from_yaw

# The detections come from the simulator (GT + noise), not from a sensor
# pipeline: no modality is claimed.
META = {
    'use_camera': False,
    'use_lidar': False,
    'use_radar': False,
    'use_map': False,
    'use_external': False,
}


def read_frames(lines: Iterable[str]) -> List[dict]:
    """Parse the non-empty lines of a tracks file (one JSON object per frame)."""
    return [json.loads(line) for line in lines if line.strip()]


def track_to_result(track: dict, sample_token: str) -> dict:
    """One track of the tracks file -> one box of the submission format.

    The tracker state uses l, w, h; the submission `size` is [w, l, h].
    The rotation is the [w, x, y, z] quaternion of the yaw.
    """
    return {
        'sample_token': sample_token,
        'translation': [track['x'], track['y'], track['z']],
        'size': [track['w'], track['l'], track['h']],
        'rotation': quat_from_yaw(track['yaw']),
        'velocity': [track['vx'], track['vy']],
        'tracking_id': str(track['id']),
        'tracking_name': track['class'],
        'tracking_score': track['score'],
    }


def build_results(frames: Iterable[dict], token_by_timestamp: Dict[int, str],
                  split_tokens: Iterable[str]) -> Tuple[Dict[str, List[dict]], List[str]]:
    """Build the `results` dict, keyed by sample token.

    Every sample of `split_tokens` gets an entry (empty if the tracker
    published nothing for it). Returns (results, tokens of the split for
    which no frame was found at all). Raises ValueError for a timestamp
    that is not a sample, or for a sample seen twice (e.g. a run with
    loop:=true).
    """
    results: Dict[str, List[dict]] = {}
    for frame in frames:
        ts = frame['timestamp_us']
        if ts not in token_by_timestamp:
            raise ValueError(f'timestamp {ts} us is not a nuScenes sample')
        token = token_by_timestamp[ts]
        if token in results:
            raise ValueError(f'sample at {ts} us seen twice: run with loop:=false')
        results[token] = [track_to_result(t, token) for t in frame['tracks']]

    missing = [tok for tok in split_tokens if tok not in results]
    for tok in missing:
        results[tok] = []
    return results, missing


def scene_sample_tokens(nusc, scene: dict) -> List[str]:
    """Sample tokens of a scene, in time order."""
    tokens = []
    token = scene['first_sample_token']
    while token:
        tokens.append(token)
        token = nusc.get('sample', token)['next']
    return tokens


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--tracks', nargs='+', required=True,
                        help='tracks files written by the tracker node, one per scene')
    parser.add_argument('--out', required=True, help='output results.json')
    parser.add_argument('--eval-set', default='mini_val')
    parser.add_argument('--version', default='v1.0-mini')
    parser.add_argument('--dataroot', default=os.environ.get('NUSC_ROOT', ''))
    args = parser.parse_args(argv)
    if not args.dataroot:
        sys.exit('dataroot is empty: set NUSC_ROOT or pass --dataroot')

    # Imported here so that the pure functions above can be tested without
    # the devkit loading a dataset.
    from nuscenes.nuscenes import NuScenes
    from nuscenes.utils.splits import create_splits_scenes

    nusc = NuScenes(version=args.version, dataroot=args.dataroot, verbose=False)
    token_by_timestamp = {s['timestamp']: s['token'] for s in nusc.sample}
    split_scenes = set(create_splits_scenes()[args.eval_set])
    scenes = [s for s in nusc.scene if s['name'] in split_scenes]
    tokens_by_scene = {s['name']: scene_sample_tokens(nusc, s) for s in scenes}
    split_tokens = [t for tokens in tokens_by_scene.values() for t in tokens]

    frames = []
    for path in args.tracks:
        with open(path) as f:
            frames += read_frames(f)

    results, missing = build_results(frames, token_by_timestamp, split_tokens)
    missing = set(missing)
    for name, tokens in tokens_by_scene.items():
        n_missing = sum(1 for t in tokens if t in missing)
        if n_missing == len(tokens):
            sys.exit(f'{name}: no frame in the tracks files. Run the tracker on every '
                     f'scene of {args.eval_set} ({", ".join(sorted(split_scenes))}).')
        if n_missing:
            print(f'warning: {name}: {n_missing}/{len(tokens)} samples without a frame '
                  '(the tracker missed a message?), exported with no tracks')
    extra = set(results) - set(split_tokens)
    if extra:
        print(f'warning: {len(extra)} samples are not in {args.eval_set}; they are '
              'kept, but the devkit evaluation will refuse them')

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w') as f:
        json.dump({'meta': META, 'results': results}, f)
    n_boxes = sum(len(v) for v in results.values())
    print(f'{args.out}: {len(results)} samples, {n_boxes} tracks')


if __name__ == '__main__':
    main()
