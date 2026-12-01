"""Tests for the results export (pure Python, no ROS and no nuScenes data)."""

import math

import pytest

from nusc_tools.export_results import build_results, read_frames, track_to_result
from nusc_tools.scene_loader import yaw_from_quaternion


def make_track(track_id=3, yaw=0.5):
    return {'id': track_id, 'class': 'car', 'score': 0.8,
            'x': 10.0, 'y': -5.0, 'z': 1.0, 'yaw': yaw,
            'l': 4.5, 'w': 1.9, 'h': 1.6, 'vx': 2.0, 'vy': -1.0, 'vz': 0.1}


def test_read_frames_skips_blank_lines():
    lines = ['{"timestamp_us": 1, "tracks": []}\n', '\n',
             '{"timestamp_us": 2, "tracks": []}\n']
    assert [f['timestamp_us'] for f in read_frames(lines)] == [1, 2]


def test_track_to_result_fields_and_size_order():
    r = track_to_result(make_track(), 'tok-a')
    assert r['sample_token'] == 'tok-a'
    assert r['translation'] == [10.0, -5.0, 1.0]
    assert r['size'] == [1.9, 4.5, 1.6]  # w, l, h: width first
    assert r['velocity'] == [2.0, -1.0]  # 2D, vz dropped
    assert r['tracking_id'] == '3'  # string, as the devkit expects
    assert r['tracking_name'] == 'car'
    assert r['tracking_score'] == 0.8


def test_track_to_result_rotation_is_wxyz_of_yaw():
    for yaw in (-3.0, -1.0, 0.0, 0.5, 3.0):
        q = track_to_result(make_track(yaw=yaw), 'tok')['rotation']
        assert len(q) == 4
        assert math.isclose(sum(c * c for c in q), 1.0)
        assert q[1] == 0.0 and q[2] == 0.0  # pure rotation around z
        assert math.isclose(yaw_from_quaternion(q), yaw, abs_tol=1e-12)


def test_build_results_maps_timestamps_and_fills_missing_samples():
    frames = [{'timestamp_us': 100, 'tracks': [make_track(1), make_track(2)]},
              {'timestamp_us': 200, 'tracks': []}]
    tokens = {100: 'a', 200: 'b', 300: 'c'}
    results, missing = build_results(frames, tokens, ['a', 'b', 'c'])
    assert [r['tracking_id'] for r in results['a']] == ['1', '2']
    assert all(r['sample_token'] == 'a' for r in results['a'])
    assert results['b'] == []  # processed, nothing published
    assert results['c'] == []  # never processed
    assert missing == ['c']


def test_build_results_unknown_timestamp_raises():
    with pytest.raises(ValueError, match='not a nuScenes sample'):
        build_results([{'timestamp_us': 999, 'tracks': []}], {100: 'a'}, ['a'])


def test_build_results_duplicate_sample_raises():
    frames = [{'timestamp_us': 100, 'tracks': []}, {'timestamp_us': 100, 'tracks': []}]
    with pytest.raises(ValueError, match='loop:=false'):
        build_results(frames, {100: 'a'}, ['a'])
