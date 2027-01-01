"""Shared helpers for the GPU SMP physics in-game tests (grab_e2e.py, pose_e2e.py).

They talk to a running game through the devbench server, so the game must already be up with the devbench
server answering, a save loaded, and you holding its lock. Nothing here launches or quits the game.
"""

import json
import math
import os
import sys
import threading
import time
import urllib.error
import urllib.request

SLOWEST_FRAME_MS = 50.0  # hdtSMP64 falls behind real time from 67 ms a frame
FRAME_RATE_ATTEMPTS = 8
GRIP_BUTTON = 1 << 2  # OpenVR k_EButton_Grip in a controller's pressed and touched masks
# NPC bases of mixed outfits and hair, the crowd the performance runs spawn.
PERF_CROWD_BASES = [0xA2C8E, 0x13297, 0x13BA3, 0x13BAB, 0x13BB8, 0x13B99, 0x13BB9, 0x13BB0, 0x13B9C, 0x13B9B]
EYE_HEIGHT = 1.6  # tracking-space height of the headset, in metres
SPAWNED_FORM_FIRST = 0xFF000000  # the test crowd's references take form ids from here up
PLAYER = 0x14
HAND_MIDDLE = (0.0, 0.0, 6.0)  # halfway from the wrist to the fingertips, in a hand's frame
CLOSE = 4.0  # game units the middle of a hand may be from where it is brought, as it pushes hair and cloth aside
QUERY_ATTEMPTS = 3
LATE_QUERY = 'the game thread did not run the query'  # how the plugin starts its answer when the game does not get to a query within 5 s
DROPPED_REQUEST = 'queued task abandoned before entry'  # in devbench's error when the game did not even begin a request, so it can be sent again
STANDSTILL_SECONDS = 1.0  # without a new frame; what a hand did in that time says nothing about the plugin


CROWD_NAMES = {'spawnTestCrowd', 'clearTestCrowd', 'refreshTestCrowd', 'turnTestCrowd', 'stripTestCrowd', 'cycleTestCrowdArmor',
               'playTestCrowdAnimation', 'setTestCrowdLoop', 'testCrowdAnimations', 'testCrowdOutfit', 'testCrowdReport',
               'setTestCrowdCloak', 'testCrowdCloaks', 'setTestCrowdArmor', 'testCrowdArmors', 'setTestCrowdIncludePlayer',
               'decapitateTestCrowd', 'testCrowdLives', 'restoreEverything', 'restoreStatus', 'actorState',
               'spawnGearCrowd', 'sweepGear', 'stopGear', 'saveCrowdRecipe', 'loadCrowdRecipe', 'crowdRecipes', 'crowdRecipe', 'crowdGearReport', 'dressActor'}


class Bench:
    """A devbench client for one game."""

    def __init__(self, port, standalone=None):
        self.port = port
        self.standalone = os.environ.get('GPUSMP_STANDALONE') == '1' if standalone is None else standalone
        self.actions_tool = 'gpusmp.actions' if self.standalone else 'openshaders.actions'

    def post(self, tool, body, timeout=30):
        """What a tool answers; a request that a stalled game dropped before it began is sent again."""
        request = urllib.request.Request(f'http://127.0.0.1:{self.port}/api/tool/{tool}', json.dumps(body).encode(), {'Content-Type': 'application/json'})
        for left in reversed(range(QUERY_ATTEMPTS)):
            try:
                return json.load(urllib.request.urlopen(request, timeout=timeout))
            except urllib.error.HTTPError as error:
                if not left or error.code != 504 or DROPPED_REQUEST not in error.read().decode(errors='replace'):
                    raise

    @staticmethod
    def owner(name):
        """The devbench owner of a command: the test crowd has its own tool owner, TestCrowd, apart from the hair colour commands."""
        return 'TestCrowd' if name in CROWD_NAMES else 'SmpPhysics'

    def command(self, name, /, **args):
        return self.post(self.actions_tool, {'action': 'invokeCommand', 'shortName': self.owner(name), 'name': name, 'args': args})

    def query(self, name, **args):
        """What a query answers; one that a stalled game did not get to is asked again."""
        for _ in range(QUERY_ATTEMPTS):
            reply = self.post(self.actions_tool, {'action': 'invokeQuery', 'shortName': self.owner(name), 'name': name, 'args': args})
            result = reply.get('result', reply) if isinstance(reply, dict) else reply
            if not isinstance(result, dict) or not str(result.get('error', '')).startswith(LATE_QUERY):
                break
        return result

    def status(self):
        return self.query('status')

    def place_hair_at_hand(self, hand, index=0, attempts=8, away=0.0):
        """Moves a test character's hair to a hand, retrying while its claim is still coming up; true when placed."""
        for _ in range(attempts):
            self.command('placeCrowdHairAtHand', hand=hand, index=index, away=away)
            time.sleep(1.0)
            if str(self.query('testCrowdReport').get('report', '')).startswith('Placed'):
                return True
        return False

    def set_settings(self, **settings):
        if self.standalone:
            return self.command('setSettings', **settings)
        return self.post('openshaders.feature', {'action': 'set', 'shortName': 'SmpPhysics', 'settings': settings}, 15)


EXIT_ENVIRONMENT = 3  # the suite could not set its scene, so nothing about the plugin was measured


class Checks:
    """Records named checks, prints each as it is made, and turns them into an exit code."""

    def __init__(self):
        self.failed = []
        self.unready = []
        self.count = 0
        self.pace = None

    def setup(self, name, ok, detail=''):
        """A precondition of the suite itself; failing it is the environment's doing, so finish() reports it apart from a check."""
        print(f"{'READY' if ok else 'UNREADY'}  {name}{('  ' + str(detail)) if detail != '' else ''}", flush=True)
        if not ok:
            self.unready.append(name)
        if self.pace:
            self.pace.reset()
        return ok

    def check(self, name, ok, detail=''):
        """A check of the plugin; one that fails after the game stood still, since the last precondition, says nothing about it and counts as one of those."""
        if not ok and self.pace and self.pace.longest >= STANDSTILL_SECONDS:
            print(f'UNREADY  {name}  {detail}  the game stood still for {self.pace.longest:.1f} s', flush=True)
            self.unready.append(name)
            return False
        self.count += 1
        print(f"{'PASS' if ok else 'FAIL'}  {name}{('  ' + str(detail)) if detail != '' else ''}", flush=True)
        if not ok:
            self.failed.append(name)
        return ok

    def finish(self):
        print(f'{self.count - len(self.failed)} of {self.count} checks passed', flush=True)
        if self.unready:
            print('not ready: ' + ', '.join(self.unready), flush=True)
        if self.failed:
            print('failed: ' + ', '.join(self.failed), flush=True)
            return 1
        return EXIT_ENVIRONMENT if self.unready else 0


def frame(bench):
    """The number of the frame the game is at. devbench gives it without the game's main thread, so also while that stands still."""
    return json.load(urllib.request.urlopen(f'http://127.0.0.1:{bench.port}/api/health', timeout=15))['frame']


class Pace(threading.Thread):
    """Keeps the longest time the game went without a new frame; another game that starts on the same GPU can starve it for seconds."""

    def __init__(self, bench):
        super().__init__(daemon=True)
        self.bench, self.lock = bench, threading.Lock()
        self.reset()

    def reset(self):
        with self.lock:
            self.since, self.longest = time.monotonic(), 0.0

    def run(self):
        last, pause = None, threading.Event()
        while not pause.wait(0.2):
            try:
                now = frame(self.bench)
            except Exception:  # the game is gone or answers something else
                now = last
            with self.lock:
                self.longest = max(self.longest, time.monotonic() - self.since)
                if now != last:
                    last, self.since = now, time.monotonic()


def frame_ms(bench, seconds):
    first, began = frame(bench), time.time()
    time.sleep(seconds)
    last, ended = frame(bench), time.time()
    return 1000.0 * (ended - began) / max(1, last - first)


def runs_fast_enough(bench, checks):
    """Whether hair and cloth can keep up with a moving hand; a game still slow from loading gets a few seconds to settle. From here on checks takes note of standstills."""
    for _ in range(FRAME_RATE_ATTEMPTS):
        measured = frame_ms(bench, 2.0)
        if measured <= SLOWEST_FRAME_MS:
            break
    checks.pace = Pace(bench)
    checks.pace.start()
    return checks.setup('the game runs fast enough', measured <= SLOWEST_FRAME_MS, f'{measured:.0f} ms a frame, at most {SLOWEST_FRAME_MS:.0f}')


SAFE_BUTTONS = ('no', 'ok', 'cancel', 'close')


def dismiss_boxes(bench):
    """Answer every open message box with No or Ok, never Yes, and return what they said."""
    seen = []
    for _ in range(5):
        box = bench.post('menu', {'action': 'describe'}, 15)
        if not box.get('messageBoxOpen'):
            break
        buttons = [str(button).lower() for button in box.get('buttons', [])]
        index = next((buttons.index(name) for name in SAFE_BUTTONS if name in buttons), len(buttons) - 1)
        seen.append(box.get('bodyText', '').strip().split('\n')[0][:60] + ' -> ' + (buttons[index] if buttons else '?'))
        bench.post('menu', {'action': 'accept', 'index': max(index, 0)}, 15)
        time.sleep(2)
    return seen


CONSOLE_MENU = 'Console Native UI Menu'


def clear_ui(bench):
    """Closes the console and every message box: an open console stalls GPU registration and a box blocks captures."""
    seen = dismiss_boxes(bench)
    try:
        bench.post('menu', {'action': 'close', 'name': CONSOLE_MENU}, 15)
    except Exception:
        pass
    return seen


def kill_one(bench, candidates, attempts=3, seconds=6):
    """Kills the first of the form ids that dies, retrying each, and returns it, or None when none does (protected and essential actors bleed out)."""
    for actor in candidates:
        ref = '%08X' % actor
        for _ in range(attempts):
            papyrus(bench, 'Actor', 'Kill', ref, [None], member=True)
            if wait_until(lambda: papyrus(bench, 'Actor', 'IsDead', ref, member=True) is True, seconds):
                return actor
    return None


def wait_until(function, seconds, step=0.5):
    """Polls function until it returns something truthy, and returns that, or None after the time is up."""
    deadline = time.time() + seconds
    while time.time() < deadline:
        try:
            value = function()
            if value:
                return value
        except Exception:
            pass
        time.sleep(step)
    return None


def papyrus(bench, script, function, ref, args=(), member=False):
    """Calls a Papyrus function through devbench and returns its value; ref is the object for a member call, else the first argument."""
    body = {'action': 'call', 'script': script, 'function': function, 'args': list(args)}
    if member:
        body['self'] = ref
    else:
        body['args'] = [ref] + body['args']
    return bench.post('papyrus', body).get('returned')


def crowd_hands(bench):
    """Each test character with a claim, by form id: its root position and its right hand relative to that root."""
    actors = sorted({c['actorFormID'] for c in bench.status()['claims'] if c['actorFormID'] >= SPAWNED_FORM_FIRST})
    hands = {}
    for actor in actors:
        ref = {'form': hex(actor)}
        root = [papyrus(bench, 'ObjectReference', f'GetPosition{a}', ref, member=True) for a in 'XYZ']
        hand = [papyrus(bench, 'NetImmerse', f'GetNodeWorldPosition{a}', ref, ('NPC R Hand [RHnd]', False)) for a in 'XYZ']
        hands[actor] = (root, [h - r for h, r in zip(hand, root)])
    return hands


def check_crowd(bench, count, first=None):
    """Stops the run unless count test characters have claims, none is culled, and at most a tenth stand still over 3 s
    (a dance can be between plays); first is an earlier crowd_hands sample, taken here if not given."""
    first = first if first is not None else crowd_hands(bench)
    time.sleep(3)
    second = crowd_hands(bench)
    still = [hex(actor) for actor in first if actor in second and math.dist(first[actor][1], second[actor][1]) < 2.0]
    culled = [c for c in bench.status()['claims'] if c['actorFormID'] >= SPAWNED_FORM_FIRST and c.get('culledOffscreen')]
    if len(first) != count or len(still) > count // 10 or culled:
        raise SystemExit(f'the crowd of {count} is not all on screen and moving: {len(first)} claimed, still {still}, culled {len(culled)}')
    return {'claimedActors': len(first), 'still': len(still), 'culled': len(culled)}


def claims_of(bench, actor):
    """The claims of this plugin on an actor by token, each with the bones it simulates."""
    return {claim['token']: claim for claim in bench.query('solverBones', actorFormID=actor).get('claims', [])}


def bone_names(claim):
    return [bone['name'] for bone in claim['bones']]


def places(bench, actor, names):
    """Where the bones of an actor with these names are; hdtSMP64 puts a prefix before the names of an armor's bones."""
    found = {}
    for word in {name.split()[0] for name in names}:
        for node in bench.query('nodeWorld', actorFormID=actor, contains=word).get('nodes', []):
            found.update({name: node['position'] for name in names if node['name'] == name or node['name'].endswith(' ' + name)})
    return found


def hair_of(bench, actor):
    """The claim that is an actor's hair, the one that hangs highest, and where its bones are."""
    claims = [(claim, places(bench, actor, bone_names(claim))) for claim in claims_of(bench, actor).values()]
    return max((row for row in claims if row[1]), key=lambda row: sum(place[2] for place in row[1].values()) / len(row[1]), default=({'bones': []}, {}))


def hand_point(bench, point, side='R'):
    """Where a point in the frame of one of the player's hands is in the world."""
    node = bench.query('nodeWorld', actorFormID=PLAYER, contains=f'NPC {side} Hand [')['nodes'][0]
    return [p + sum(r * o for r, o in zip(row, point)) for p, row in zip(node['position'], node['rotation'])]


def move_player(bench, delta):
    position = bench.post('inspect', {'kind': 'scene'})['position']
    values = [position[axis] for axis in 'xyz'] if isinstance(position, dict) else position
    for axis, value, change in zip('xyz', values, delta):
        bench.post('console', {'command': f'player.setpos {axis} {value + change:.2f}'})


def gap_to(bench, target, point=HAND_MIDDLE, side='R'):
    """How far a point in the frame of a hand has to go along each axis to the place target gives; wait_until tries again when there is none."""
    place = target()
    if not place:
        raise LookupError('what the hand is brought to is gone')
    return [t - h for t, h in zip(place, hand_point(bench, point, side))]


def bring(bench, target, point=HAND_MIDDLE, side='R', close=CLOSE):
    """Moves the player until a point in the frame of a hand is at the place target gives; true once it is."""
    def near():
        gap = gap_to(bench, target, point, side)
        if math.hypot(*gap) <= close:
            return True
        move_player(bench, gap)
        return False
    return bool(wait_until(near, 12, 0.7))


def pose(x, y, z):
    """An OpenVR device-to-absolute 3x4 row-major matrix: no rotation, at the given tracking-space position."""
    return [1.0, 0.0, 0.0, x, 0.0, 1.0, 0.0, y, 0.0, 0.0, 1.0, z]


def _device(index, role, position, pressed, packet):
    squeeze = 1.0 if pressed else 0.0
    mask = GRIP_BUTTON if pressed else 0
    return {'angularVelocity': [0, 0, 0], 'available': True, 'connected': True, 'deviceClass': 2, 'index': index, 'matrix': pose(*position), 'role': role,
            'trackingResult': 200, 'valid': True, 'velocity': [0, 0, 0],
            'controller': {'axes': [[0, 0], [0, 0], [squeeze, 0], [0, 0], [0, 0]], 'packetNumber': packet, 'pressed': mask, 'touched': mask}}


def tracked_frames(duration_ms, left, right, step_ms=50):
    """Frames for a vrTrackedSet sequence.

    left and right are functions of the time in milliseconds returning ((x, y, z), gripPressed) for that controller,
    in tracking space. The headset stays at standing eye height.
    """
    frames = []
    packet = 1
    for t in range(0, duration_ms, step_ms):
        left_position, left_pressed = left(t)
        right_position, right_pressed = right(t)
        frames.append({'tMs': t, 'originCode': 1,
                       'hmd': {'angularVelocity': [0, 0, 0], 'available': True, 'connected': True, 'deviceClass': 1, 'index': 0, 'matrix': pose(0.0, EYE_HEIGHT, 0.0),
                               'role': 'hmd', 'trackingResult': 200, 'valid': True, 'velocity': [0, 0, 0]},
                       'left': _device(1, 'left', left_position, left_pressed, packet),
                       'right': _device(2, 'right', right_position, right_pressed, packet)})
        packet += 1
    return frames


def felt(grip):
    """How often each kind of vibration started, and the pulses sent, from the grip part of the status."""
    haptics = grip.get('haptics', {})
    return {**haptics.get('counts', {}), 'pulsesSent': haptics.get('pulsesSent', 0)}


def start_tracked_sequence(bench, frames, owner, control=None):
    """Starts a vrTrackedSet sequence, or gives the running one that control belongs to new frames, and returns what stops it."""
    reply = bench.post('input', {'action': 'sequence', 'device': 'vrTrackedSet', 'frames': frames, 'owner': owner, **(control or {})})
    if not reply.get('queued'):
        sys.exit(f'the tracked sequence was not queued: {reply}')
    return {'owner': owner, 'controlToken': reply['controlToken']}


def stop_tracked_sequence(bench, control):
    try:
        bench.post('input', {'action': 'stop', 'device': 'vrTrackedSet', **control})
    except urllib.error.HTTPError as error:
        print(f'stopping the tracked sequence failed: {error}', flush=True)
