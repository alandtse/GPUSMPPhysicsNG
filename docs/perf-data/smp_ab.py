"""A/B on one session: hdtSMP64 only vs standalone GPUSMPPhysicsNG (the in-tree Open Shaders arm is gone).

Holds the game lock already, game running with both plugins loaded and a save loaded.
Usage: python smp_ab.py [port] [sizes, e.g. 0,10,20]   Output: smp_ab_<vr|se>_results.json next to this file and a table.
The crowd loops the default dance and is timed from an overhead free camera that shows all of it; the run stops
if a character has no claim, is culled, or stands still (two hand samples 3 s apart; a tenth may be between dances).
SMP_AB_ARMOR=<name part> dresses the crowd in that body armor first (the Yue Qingshu Dress is 'Qingshu').
SMP_AB_WORLD=1 switches world geometry collision on for the plugin's arm and marks the output file with _walls.
"""
import json
import math
import os
import pathlib
import sys
import time
import urllib.error
import urllib.request

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / 'tools' / 'hair-tune'))
import ingame

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8921
GAME = 'SE' if PORT == 8920 else 'VR'
BUDGET_MS = 16.67 if GAME == 'SE' else 11.11
GAME_DIR = {'SE': 'Skyrim Special Edition', 'VR': 'SkyrimVR'}[GAME]
SIZES = [int(n) for n in sys.argv[2].split(',')] if len(sys.argv) > 2 else [0, 5, 10, 20, 30]
SETTLE = 6
WINDOW = 15
WORLD = os.environ.get('SMP_AB_WORLD') == '1'
ARMOR = os.environ.get('SMP_AB_ARMOR', '')
port = ingame.Bench(PORT, standalone=True)
SCENE = {}  # where the player stood and where the camera was, per crowd size, saved beside the results


def state():
    for attempt in range(60):
        try:
            return _state()
        except urllib.error.HTTPError as error:
            if error.code != 504:
                raise
            time.sleep(3)
    raise RuntimeError('devbench kept answering 504')


def _state():
    request = urllib.request.Request(f'http://127.0.0.1:{PORT}/api/tool/inspect', json.dumps({'kind': 'state'}).encode(), {'Content-Type': 'application/json'})
    return json.loads(urllib.request.urlopen(request, timeout=10).read())


def fps(seconds):
    a = state()['frame']
    t = time.time()
    time.sleep(seconds)
    b = state()['frame']
    return (b - a) / (time.time() - t)


UNTHROTTLED = dict(GrabStrands=False, MaxClaims=256, MaxSimulatedClaims=256, SimulationDistance=20000.0, MinScreenSizePercent=0.0)
HDT_CONFIGS = pathlib.Path(os.environ.get('GSP_STEAM_COMMON', 'E:/SteamLibrary/steamapps/common')) / GAME_DIR / 'Data/SKSE/Plugins/hdtSkinnedMeshConfigs'


def hdt_config():
    """The smp settings hdtSMP64 runs with: userConfigs.json overrides configs.json one value at a time."""
    def smp(name):
        return json.loads((HDT_CONFIGS / name).read_text(encoding='utf-8-sig')).get('smp', {})

    return smp('configs.json') | (smp('userConfigs.json') if (HDT_CONFIGS / 'userConfigs.json').exists() else {})


def check_hdt_unthrottled():
    cfg = hdt_config()
    ok = (not cfg['autoAdjustMaxSkeletons'] and cfg['maximumActiveSkeletons'] >= 100 and cfg['budgetMs'] >= 100 and cfg['minCullingDistance'] >= 20000 and cfg['minScreenSizePercent'] == 0)
    print('hdtSMP64 throttling config', {k: cfg[k] for k in ('autoAdjustMaxSkeletons', 'maximumActiveSkeletons', 'budgetMs', 'minCullingDistance', 'minScreenSizePercent')}, flush=True)
    if not ok:
        raise SystemExit('hdtSMP64 is still throttled; edit configs.json and userConfigs.json (backed up) and restart the game first')


def arm(name):
    port.set_settings(Enabled=(name == 'port'), WorldGeometry=WORLD, **UNTHROTTLED)
    port.command('reevaluate')


def measure(name, size):
    arm(name)
    time.sleep(SETTLE)
    if name == 'port':
        port.command('gpuPassTiming', enabled=True, reset=True)
    rate = fps(WINDOW)
    status = port.status() if name == 'port' else {}
    row = {'arm': name, 'crowd': size, 'fps': round(rate, 2), 'frameMs': round(1000.0 / rate, 3),
           'claims': status.get('claimCount', len(status.get('claims', []))), 'stepUs': status.get('totalStepMicroseconds')}
    if name == 'port':
        stats = port.query('gpuPassStats')
        row['gpuPasses'] = {p['name']: round(p['msPerFrame'], 4) for p in stats.get('passes', [])}
        row['gpuFrames'] = stats.get('frames')
        row['worldTriangles'] = (status.get('gpuContactWork') or {}).get('worldTriangles')
        port.command('gpuPassTiming', enabled=False)
    print(row, flush=True)
    return row


def frame_crowd(size):
    first = ingame.crowd_hands(port)
    if len(first) != size:
        raise SystemExit(f'{len(first)} of {size} test characters have claims')
    roots = [root for root, _ in first.values()]
    cx, cy = (sum(r[0] for r in roots) / len(roots), sum(r[1] for r in roots) / len(roots))
    floor = min(r[2] for r in roots)
    span = max(200.0, max(r[0] for r in roots) - min(r[0] for r in roots), max(r[1] for r in roots) - min(r[1] for r in roots))
    player = [ingame.papyrus(port, 'ObjectReference', f'GetPosition{a}', {'form': '0x14'}, member=True) for a in 'XY']
    yaw = math.atan2(cx - player[0], cy - player[1])
    camera = {'x': cx - math.sin(yaw) * span * 1.3, 'y': cy - math.cos(yaw) * span * 1.3, 'z': floor + span * 1.4, 'pitch': 0.75, 'yaw': yaw}
    port.post('camera', {'action': 'freecam', 'on': True})
    port.post('camera', {'action': 'drive', **camera})
    SCENE[size] = {'player': player, 'crowdCentre': [cx, cy], 'floor': floor, 'span': span, 'camera': camera}
    print('framed', size, ingame.check_crowd(port, size, first), flush=True)


check_hdt_unthrottled()
st = state()
port.command('spawnTestCrowd', count=5, bases=ingame.PERF_CROWD_BASES[:5])
time.sleep(15)
for warm in ('port', 'hdt'):
    arm(warm)
    for attempt in range(40):
        if fps(5) > 10:
            break
    time.sleep(5)
port.command('clearTestCrowd')
print('warm-up done', flush=True)

print('state', {k: st.get(k) for k in ('vr', 'frameGenActive', 'frame')}, flush=True)
results = []
for size in SIZES:
    port.command('clearTestCrowd')
    arm('hdt')
    time.sleep(2)
    if size:
        port.command('spawnTestCrowd', count=size, bases=(ingame.PERF_CROWD_BASES * 3)[:size])
        time.sleep(10 + size * 0.5)
        if ARMOR:
            port.command('setTestCrowdArmor', name=ARMOR)
            time.sleep(20)
        port.command('setTestCrowdLoop', enabled=True)
        port.command('playTestCrowdAnimation', idle='')
        time.sleep(2)
        report = str(port.query('testCrowdReport').get('report', ''))
        print('dance', report, flush=True)
        if f'on {size} of {size}' not in report:
            raise SystemExit(f'the crowd of {size} is not dancing: {report}')
        arm('port')
        time.sleep(SETTLE)
        frame_crowd(size)
    for name in ('hdt', 'port', 'hdt'):
        results.append(measure(name, size))
arm('hdt')
port.command('setTestCrowdLoop', enabled=False)
port.post('camera', {'action': 'freecam', 'on': False})
port.command('clearTestCrowd')
RUN_NAME = f'{time.strftime("%Y-%m-%d")}_{"_".join(map(str, SIZES))}{"_walls" if WORLD else ""}'
json.dump(results, open(pathlib.Path(__file__).with_name(f'smp_ab_{GAME.lower()}_results_{RUN_NAME}.json'), 'w'), indent=1)
meta = {'date': time.strftime('%Y-%m-%d %H:%M'), 'save': os.environ.get('SMP_AB_SAVE', ''), 'sizes': SIZES, 'armor': ARMOR, 'world': WORLD, 'scene': SCENE,
        'hdtConfig': hdt_config(), 'plugin': UNTHROTTLED, 'bases': ingame.PERF_CROWD_BASES}
json.dump(meta, open(pathlib.Path(__file__).with_name(f'smp_ab_{GAME.lower()}_scene_{RUN_NAME}.json'), 'w'), indent=1)
print('RESULT DONE', flush=True)
