"""Measure what the world floor and the world triangles cost with a test crowd, with Tracy zone times.

Run it on a running game (GSP_PORT, default 8920) with a save loaded, built with --tracy=y, under a perf-test lock.
Every throttle is lifted and the same crowd is spawned for each arm: no floor, floor, floor with world triangles,
and with --reverse the same last to first. Each arm is captured while the player stands and while the player runs.

    python tools/game/crowd_perf.py --tracy-tools F:/tmp/tracy_tools --out F:/Temp/crowd_perf [--count 24] [--reverse]
"""

import argparse
import csv
import io
import json
import os
import pathlib
import subprocess
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'hair-tune'))
import ingame  # noqa: E402
import perf_check  # noqa: E402
import world_e2e  # noqa: E402

MIN_CAPTURE_SECONDS = 3.0
UNTHROTTLED = {'MaxClaims': 256, 'MaxSimulatedClaims': 256, 'SimulationDistance': 20000.0, 'MinScreenSizePercent': 0.0}
ARMS = {'noFloor': {'WorldFloor': False, 'WorldGeometry': False},
        'floor': {'WorldFloor': True, 'WorldGeometry': False},
        'floorAndWalls': {'WorldFloor': True, 'WorldGeometry': True}}
ORDER = ('noFloor', 'floor', 'floorAndWalls')
LOAD_SECONDS = 90
SETTLE_LIMIT_SECONDS = 60
STABLE_POLLS = 2


def percentile(values, share):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(share * len(ordered)))]


def zones(tools, trace, frames, prefix='SmpPhysics::'):
    """Per plugin zone of a capture: calls, milliseconds per frame, and the mean, 95th percentile and longest call."""
    text = subprocess.run([str(tools / 'csvexport' / 'Release' / 'tracy-csvexport.exe'), '-u', str(trace)],
                          capture_output=True, text=True, check=True).stdout
    times = {}
    for row in csv.DictReader(io.StringIO(text)):
        if row['name'].startswith(prefix):
            times.setdefault(row['name'][len(prefix):], []).append(int(row['exec_time_ns']) / 1e6)
    return {name: {'calls': len(values), 'msPerFrame': round(sum(values) / frames, 4), 'meanMs': round(sum(values) / len(values), 4),
                   'p95Ms': round(percentile(values, 0.95), 4), 'maxMs': round(max(values), 4)} for name, values in times.items()}


def capture(bench, tools, trace, seconds, prefix='SmpPhysics::', during=None):
    """Capture seconds of Tracy zones and return them with the frame time over the same span; during runs once the capture is connected."""
    process = subprocess.Popen([str(tools / 'capture' / 'Release' / 'tracy-capture.exe'), '-o', str(trace), '-a', '127.0.0.1',
                                '-p', '8086', '-s', str(int(seconds)), '-f'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(1.0)  # the connection handshake, so the frame count covers captured time
    first, began = perf_check.frame(bench), time.time()
    if during:
        during()
    time.sleep(seconds - 1.5)
    last, ended = perf_check.frame(bench), time.time()
    output = process.communicate(timeout=60)[0]
    if process.returncode != 0 or not trace.exists():
        raise SystemExit(f'tracy-capture failed ({process.returncode}): {output[-600:]}')
    frame_ms = 1000.0 * (ended - began) / max(1, last - first)
    return {'frameMs': round(frame_ms, 3), 'zones': zones(tools, trace, max(1.0, seconds * 1000.0 / frame_ms), prefix)}


def settle(bench):
    """Wait until no claim has been added or dropped for STABLE_POLLS polls; registering claims stalls whole frames."""
    seen, stable, end = None, 0, time.time() + SETTLE_LIMIT_SECONDS
    while stable < STABLE_POLLS:
        if time.time() > end:
            raise SystemExit(f'the claims did not settle in {SETTLE_LIMIT_SECONDS} s')
        time.sleep(3)
        status = bench.status()
        now = tuple(sorted(claim['token'] for claim in status.get('claims', [])))
        stable = stable + 1 if now == seen else 0
        seen = now


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tracy-tools', required=True, help='folder holding capture/ and csvexport/ builds of Tracy')
    parser.add_argument('--out', required=True, help='folder for the captures and results.jsonl')
    parser.add_argument('--count', type=int, default=24)
    parser.add_argument('--seconds', type=float, default=8.0)
    parser.add_argument('--cell', default='WhiterunOrigin')
    parser.add_argument('--reverse', action='store_true', help='run the arms last to first, to balance drift over two launches')
    parser.add_argument('--arms', nargs='+', choices=ORDER, default=list(ORDER), help='the arms to run')
    arguments = parser.parse_args()
    if arguments.seconds < MIN_CAPTURE_SECONDS:
        parser.error(f'--seconds must be at least {MIN_CAPTURE_SECONDS}')
    order = [name for name in ORDER if name in arguments.arms]
    tools, out = pathlib.Path(arguments.tracy_tools), pathlib.Path(arguments.out)
    out.mkdir(parents=True, exist_ok=True)
    bench = ingame.Bench(int(os.environ.get('GSP_PORT', '8920')), standalone=True)

    bench.post('console', {'command': f'coc {arguments.cell}'}, 15)
    time.sleep(8)
    if not ingame.wait_until(lambda: bench.post('inspect', {'kind': 'state'}, 15).get('playerLoaded'), LOAD_SECONDS, 2):
        raise SystemExit(f'coc {arguments.cell} did not finish')
    time.sleep(5)
    print('boxes', ingame.dismiss_boxes(bench), flush=True)
    compiled = ingame.wait_until(lambda: not bench.post('inspect', {'kind': 'shadercache'}, 15).get('compiling'), 90, 5)
    print('shader compile', 'finished' if compiled else 'still running', flush=True)
    start = {'pos': world_e2e.position_of_player(bench), 'angle': 0.0}

    try:
        for index, name in enumerate(order[::-1] if arguments.reverse else order):
            bench.command('clearTestCrowd')
            perf_check.papyrus(bench, 'SetPosition', start['pos'])
            perf_check.papyrus(bench, 'SetAngle', [0.0, 0.0, start['angle']])
            bench.set_settings(Enabled=True, **UNTHROTTLED, **ARMS[name])
            bench.command('reevaluate')  # a floor is chosen as a claim is set up
            bench.command('spawnTestCrowd', count=arguments.count, bases=(ingame.PERF_CROWD_BASES * 3)[:arguments.count])
            settle(bench)
            for motion in ('standing', 'running'):
                before = bench.status().get('worldFeed') or {}
                if motion == 'running':
                    perf_check.key(bench, 'down', 'W')
                try:
                    bench.command('gpuPassTiming', enabled=True, reset=True)
                    measured = capture(bench, tools, out / f'{index}_{name}_{motion}.tracy', arguments.seconds)
                    stats = bench.query('gpuPassStats')
                finally:
                    perf_check.key(bench, 'up', 'W')
                    bench.command('gpuPassTiming', enabled=False)
                status = bench.status()
                feed = status.get('worldFeed') or {}
                passes = {entry['name'].split('::')[-1]: entry for entry in stats.get('passes', [])}
                line = {'arm': name, 'order': index, 'motion': motion, 'crowd': arguments.count,
                        'claims': status.get('gpuClaimCount'), 'floors': sum(1 for claim in status.get('claims', []) if claim.get('worldFloor')),
                        'worldTriangles': status['gpuContactWork']['worldTriangles'], 'gathers': feed.get('gathers', 0) - before.get('gathers', 0),
                        'changedBodyGathers': feed.get('changedBodyGathers', 0) - before.get('changedBodyGathers', 0), 'worldFeed': feed,
                        'gpuMsPerStep': {key: round(entry['msPerFrame'] / entry['callsPerFrame'], 4) for key, entry in passes.items()
                                         if key in perf_check.PASSES and entry['callsPerFrame']}, **measured}
                print(json.dumps(line), flush=True)
                with open(out / 'results.jsonl', 'a', encoding='utf-8') as file:
                    file.write(json.dumps(line) + '\n')
    finally:
        perf_check.key(bench, 'up', 'W')
        bench.command('clearTestCrowd')
        bench.set_settings(WorldFloor=True, WorldGeometry=False)
    print('RESULT DONE', flush=True)


if __name__ == '__main__':
    main()
