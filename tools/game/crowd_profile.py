"""Profile a dancing crowd: where this plugin's time goes against hdtSMP64 alone, with Tracy zones, in one launch.

Run it on a running game (GSP_PORT, default 8920) with the plugin built with --tracy=y, hdtSMP64's throttles lifted
(configs.json, see AGENTS.md) and a save loaded, under a perf-test lock. One free camera is held for every arm; the
default suits claude_monk_robes in Dragonsreach, where the crowd spawns in front of the player.
Arms, each a frame time over --seconds:
  crowd 0: hdt (the plugin off), port (the plugin on, Tracy).
  crowd N, dancing and checked on screen and moving: hdt; floor (the plugin claims every rig but steps one, so neither
  plugin simulates the crowd); port (Tracy and GPU passes); noContacts (the plugin without its contact passes); hdt again.
What each plugin adds over the floor is its physics cost for the same rigs. Output: one JSON file in --out.

    python tools/game/crowd_profile.py --tracy-tools F:/Builds/tracy_tools --out F:/Temp/crowd_profile [--count 30]
"""

import argparse
import json
import os
import pathlib
import sys
import time

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'hair-tune'))
import crowd_perf  # noqa: E402
import ingame  # noqa: E402
import perf_check  # noqa: E402

UNTHROTTLED = {**crowd_perf.UNTHROTTLED, 'GrabStrands': False, 'HapticStrength': 0, 'RigidContacts': True}
ARMS = {'hdt': {'Enabled': False}, 'floor': {'Enabled': True, 'MaxSimulatedClaims': 1}, 'port': {'Enabled': True},
        'noContacts': {'Enabled': True, 'RigidContacts': False}}
SETTLE_SECONDS = 6
REGISTER_SECONDS = 12


def arm(bench, name, tools, out, label, seconds):
    bench.set_settings(**{**UNTHROTTLED, **ARMS[name]})
    bench.command('reevaluate')
    time.sleep(SETTLE_SECONDS)
    row = {'arm': name, 'label': label}
    if name in ('port', 'noContacts'):
        bench.command('gpuPassTiming', enabled=True, reset=True)
    if name == 'port' and tools:
        row.update(crowd_perf.capture(bench, tools, out / f'{label}_{name}.tracy', seconds, prefix=''))
    else:
        row['frameMs'] = round(perf_check.frame_ms(bench, seconds), 3)
    if name in ('port', 'noContacts', 'floor'):
        status = bench.status()
        claims = status.get('claims', [])
        row.update(claims=len(claims), stepped=sum(1 for c in claims if not c.get('culledByBudget')), contactWork=status.get('gpuContactWork'))
    if name in ('port', 'noContacts'):
        stats = bench.query('gpuPassStats')
        row['gpuPasses'] = {p['name'].split('::')[-1]: round(p['msPerFrame'], 4) for p in stats.get('passes', [])}
        bench.command('gpuPassTiming', enabled=False)
    print(json.dumps({k: v for k, v in row.items() if k not in ('zones', 'contactWork', 'gpuPasses')}), flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--tracy-tools', help='folder holding capture/Release/tracy-capture.exe and csvexport/Release/tracy-csvexport.exe; '
                                              'omitted, no Tracy capture')
    parser.add_argument('--out', required=True)
    parser.add_argument('--count', type=int, default=30)
    parser.add_argument('--seconds', type=float, default=12.0)
    parser.add_argument('--camera', default='-270,2750,500,0.75,3.14159', help='free camera x,y,z,pitch,yaw held for every arm')
    arguments = parser.parse_args()
    bench = ingame.Bench(int(os.environ.get('GSP_PORT', '8920')), standalone=True)
    out = pathlib.Path(arguments.out)
    out.mkdir(parents=True, exist_ok=True)
    tools = pathlib.Path(arguments.tracy_tools) if arguments.tracy_tools else None
    x, y, z, pitch, yaw = (float(v) for v in arguments.camera.split(','))
    bench.post('camera', {'action': 'freecam', 'on': True})
    bench.post('camera', {'action': 'drive', 'x': x, 'y': y, 'z': z, 'pitch': pitch, 'yaw': yaw})
    rows = []
    try:
        for name in ('hdt', 'port'):
            rows.append(arm(bench, name, tools, out, 'crowd0', arguments.seconds))
        bench.set_settings(**{**UNTHROTTLED, **ARMS['hdt']})
        bench.command('spawnTestCrowd', count=arguments.count, bases=(ingame.PERF_CROWD_BASES * 3)[:arguments.count])
        time.sleep(10 + arguments.count * 0.5)
        bench.command('setTestCrowdLoop', enabled=True)
        bench.command('playTestCrowdAnimation', idle='')
        def register():
            bench.set_settings(**{**UNTHROTTLED, **ARMS['port']})
            bench.command('reevaluate')

        if tools:
            registered = crowd_perf.capture(bench, tools, out / f'crowd{arguments.count}_register.tracy', REGISTER_SECONDS, prefix='', during=register)
            print(json.dumps({'arm': 'register', 'frameMs': registered['frameMs']}), flush=True)
            time.sleep(SETTLE_SECONDS)
        else:
            register()
            time.sleep(SETTLE_SECONDS)
        rows.append({'arm': 'check', **ingame.check_crowd(bench, arguments.count)})
        label = f'crowd{arguments.count}'
        for name in ('hdt', 'floor', 'port', 'noContacts', 'hdt'):
            rows.append(arm(bench, name, tools, out, label, arguments.seconds))
    finally:
        bench.set_settings(**{**UNTHROTTLED, **ARMS['hdt']})
        bench.post('camera', {'action': 'freecam', 'on': False})
        path = out / f'crowd_profile_{time.strftime("%Y-%m-%d_%H%M")}.json'
        path.write_text(json.dumps(rows, indent=1))
        print('wrote', path, flush=True)


if __name__ == '__main__':
    main()
