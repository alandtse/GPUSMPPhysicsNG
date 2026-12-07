"""Measure the CPU time of the engine's Havok world step in three scenes, to judge whether it is worth optimising.

Run it on a running game (GSP_PORT, default 8920) with a save loaded and its lock held. It times the step where the
save stands, in an exterior cell, and with a test crowd killed into ragdolls, and prints one JSON line per scene.

    python tools/game/havok_step_probe.py [--exterior WhiterunOrigin] [--seconds 25] [--ragdolls 12] [--out FILE]

The step's time includes the wait for the world write lock and the step listeners. Frame time is wall time over the
engine's frame counter, so the step can be stated as a share of the frame.
"""

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'hair-tune'))
import ingame  # noqa: E402

LOAD_SECONDS = 90


def state(bench):
    return bench.post('inspect', {'kind': 'state'}, 15)


def sample(bench, scene, seconds):
    """Reset the timer, let the scene run, and return its step statistics with the frame time over the same span."""
    bench.command('havokStepTiming', enabled=True, reset=True)
    first, began = state(bench)['frame'], time.time()
    time.sleep(seconds)
    last, ended = state(bench)['frame'], time.time()
    stats = bench.query('havokStepStats')
    stats['scene'] = scene
    stats['frameMs'] = 1000.0 * (ended - began) / max(1, last - first)
    stats['stepShareOfFrame'] = stats['msPerSteppedFrame'] * stats['steppedFrames'] / max(1e-9, stats['frameMs'] * max(1, stats['frames']))
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--exterior', default='WhiterunOrigin', help='cell to coc to for the exterior scene; empty skips it')
    parser.add_argument('--seconds', type=float, default=25.0)
    parser.add_argument('--ragdolls', type=int, default=12, help='test characters to kill for the ragdoll scene; 0 skips it')
    parser.add_argument('--out', help='also append the JSON lines to this file')
    arguments = parser.parse_args()
    bench = ingame.Bench(int(os.environ.get('GSP_PORT', '8920')), standalone=True)
    if not state(bench).get('playerLoaded'):
        raise SystemExit('no save is loaded')

    results = []

    def record(scene):
        stats = sample(bench, scene, arguments.seconds)
        results.append(stats)
        print(json.dumps(stats), flush=True)

    try:
        record('save')
        if arguments.exterior:
            bench.post('console', {'command': f'coc {arguments.exterior}'}, 15)
            time.sleep(8)
            if not ingame.wait_until(lambda: state(bench).get('playerLoaded'), LOAD_SECONDS, 2):
                raise SystemExit(f'coc {arguments.exterior} did not finish in {LOAD_SECONDS} s; blocked by {state(bench).get("blockedBy")}')
            time.sleep(8)
            print('boxes', ingame.dismiss_boxes(bench), flush=True)
            record('exterior')
        if arguments.ragdolls > 0:
            bench.command('spawnTestCrowd', count=arguments.ragdolls, excludeUnkillable=True)
            time.sleep(6)
            bench.command('decapitateTestCrowd', index=-1)
            time.sleep(1)
            print('boxes', ingame.dismiss_boxes(bench), flush=True)
            record('ragdolls')
            lives = bench.query('testCrowdLives')
            results[-1]['ragdollsDead'] = sum(1 for life in lives if life['dead'])
            print(json.dumps({'ragdollsDead': results[-1]['ragdollsDead'], 'of': len(lives)}), flush=True)
            bench.command('clearTestCrowd')
    finally:
        bench.command('havokStepTiming', enabled=False)
    if arguments.out:
        with open(arguments.out, 'a', encoding='utf-8') as file:
            for stats in results:
                file.write(json.dumps(stats) + '\n')


if __name__ == '__main__':
    main()
