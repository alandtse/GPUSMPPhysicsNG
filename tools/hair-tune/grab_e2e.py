"""VR strand grab test with injected controllers: no headset and no person needed.

    python tools/hair-tune/grab_e2e.py [--port 8921]

Needs a VR game that is already running (the SteamVR null driver is fine) with the devbench server answering, a
save loaded, and you holding the VR lock. The script turns GPU SMP Physics on, spawns a frozen test character, injects
controller poses and grip state through devbench's vrTrackedSet input, moves the player to bring a hand to the
character's hair and checks the grab path:

  rest, open hands       -> nothing held, HIGGS free on both hands
  hand beside the hair   -> the palm points at nothing and HIGGS keeps the hand
  palm on the hair       -> the palm points at hair, strands are in reach but not held, HIGGS is kept from that hand only
  grip squeezed          -> the hand closes, strands are held, the controller vibrates
  hand moved while held  -> the held points go with the hand, the hair is pulled away from its animation pose and the controller ticks as it is pulled
  hand pulled far away   -> the strands are dropped, which the controller tells once, and not grabbed again until the grip opens
  grip released          -> nothing held
  other hand on the hair -> HIGGS is given back to the first and taken from the other
  crowd removed          -> HIGGS free on both hands again

It does not check the weapon gate: injected controller state produces no Ready Weapon events in the game.
Exit code 0 when every check passes.
"""

import argparse
import math
import statistics
import sys
import time

import ingame

REST_LEFT = (-0.2, 1.2, -0.35)
REST_RIGHT = (0.2, 1.2, -0.35)
PULL_RIGHT = (0.32, 1.23, -0.35)  # aside and slightly up; straight up or back, strands get taut and slip at some places
FAR_RIGHT = (1.1, 1.2, -0.35)
OPEN_UNTIL_MS = 15000
PULL_START_MS = 20000
PULL_END_MS = 24000
FAR_START_MS = 26000
FAR_END_MS = 29000
HOLD_UNTIL_MS = 34000
END_MS = 52000
SETTLE_SECONDS = 7.0  # for released hair to stop swinging
ON_PALM = (0.0, -4.3, 6.5)  # 2 units off the palm along its normal, in a hand's frame: half of what hair may lie behind a body part
SPREAD = 5.0                       # game units between the places a palm is laid on hair
STAYS_SECONDS = 1.2                # how long the palm must stay pointed at hair before the test goes on
MINIMUM_PULLED_DISPLACEMENT = 0.5  # game units the held hair must sit from its animation pose while pulled
NEAR_MISS = 40.0                   # game units between the hair and the hand's line: past grab reach (5) and past the width of a lock of hair
MAXIMUM_PLAYER_DRIFT = 3.0         # game units the player may move while a hand is at a character's hair
MINIMUM_STRAND_FOLLOW = 4.0        # game units half of the held points must go with the hand, which goes 8.7 to PULL_RIGHT; they go 6 to 8, at an open hand 0 to 1
MAXIMUM_REST_DISTANCE = 3.0        # game units a held strand may be from the hand when the hand is still; the plugin takes anything farther for a pull (kSlackTension)


def right_hand(t):
    if t < PULL_START_MS:
        position = REST_RIGHT
    elif t < PULL_END_MS:
        fraction = (t - PULL_START_MS) / (PULL_END_MS - PULL_START_MS)
        position = tuple(a + (b - a) * fraction for a, b in zip(REST_RIGHT, PULL_RIGHT))
    elif t < FAR_START_MS:
        position = PULL_RIGHT
    elif t < FAR_END_MS:
        fraction = (t - FAR_START_MS) / (FAR_END_MS - FAR_START_MS)
        position = tuple(a + (b - a) * fraction for a, b in zip(PULL_RIGHT, FAR_RIGHT))
    else:
        position = FAR_RIGHT
    return position, OPEN_UNTIL_MS <= t < HOLD_UNTIL_MS


def left_hand(t):
    return REST_LEFT, False


def held_points(bench):
    """Where the held points of the strands are in the world, by claim token and bone."""
    return {(entry['token'], entry['bone']): entry['position'] for entry in bench.status().get('heldStrands') or []}


def player_position(bench):
    camera = bench.post('camera', {'action': 'get'}, 10)
    return [camera.get('camX', 0.0), camera.get('camY', 0.0), camera.get('camZ', 0.0)]


def hands(bench):
    grip = bench.status().get('grip', {})
    return {hand['hand']: hand for hand in grip.get('hands', [])}, grip


def back_of_hand(bench, hand):
    """The direction the back of a hand faces; the palm faces the other way."""
    side = hand[0].upper()
    return [b - a for a, b in zip(ingame.hand_point(bench, (0.0, 0.0, 0.0), side), ingame.hand_point(bench, (0.0, 1.0, 0.0), side))]


def places_on_hair(bench, actor, hand):
    """Where the free half of an actor's strands hangs, from the side a hand comes from to the far one, so that no body part is before the hair."""
    claim, where = ingame.hair_of(bench, actor)
    back = back_of_hand(bench, hand)
    longest = max((bone.get('reach', 0.0) for bone in claim['bones']), default=0.0)
    free = [where[bone['name']] for bone in claim['bones'] if bone['name'] in where and bone.get('reach', 0.0) >= longest / 2]
    spread = []
    for place in sorted(free, key=lambda place: sum(p * b for p, b in zip(place, back)), reverse=True):
        if all(math.dist(place, other) >= SPREAD for other in spread):
            spread.append(place)
    return spread


def lay_palm_on_hair(bench, places, hand, until):
    """Moves the player to lay a palm on one place after the other until it stays pointed at hair there; returns that place, or None once the time is up."""
    def stays():
        end = time.time() + STAYS_SECONDS
        while time.time() < end:
            if hands(bench)[0][hand]['palmTarget'] != 'hair':
                return False
            time.sleep(0.2)
        return True

    for place in places:
        if time.time() > until:
            break
        if ingame.bring(bench, lambda: place, ON_PALM, hand[0].upper(), 1.0) and stays():
            return place
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8921)
    args = parser.parse_args()

    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    if not ingame.runs_fast_enough(bench, checks):
        return checks.finish()
    token = None
    collision_off = False
    wind = bench.query('settings')['WindStrength']
    try:
        bench.set_settings(Enabled=True, CollisionEnabled=True, BodyContacts=True, GrabStrands=True, HapticStrength=1.0, WindStrength=0.0)
        bench.command('spawnTestCrowd', count=1)
        if not ingame.wait_until(lambda: bench.status().get('claimCount', 0) >= 1, 60):
            checks.check('hair is claimed', False, 'no claims after the crowd spawned')
            return checks.finish()
        time.sleep(3)
        bench.command('reevaluate')
        time.sleep(5)
        outfit = bench.query('testCrowdOutfit')
        actor = outfit[0]['actorFormID'] if outfit else 0
        if not checks.setup('a test character stands', bool(outfit), hex(actor)):
            return checks.finish()

        # With a hand at its hair the character overlaps the player and would shove it, so the player's collision is off for the run.
        bench.post('console', {'command': 'tcl'}, 10)
        collision_off = True
        started = time.time()
        token = ingame.start_tracked_sequence(bench, ingame.tracked_frames(END_MS, left_hand, right_hand), 'grab-e2e')

        def at(seconds):
            wait = started + seconds - time.time()
            if wait > 0:
                time.sleep(wait)

        at(2.5)
        state, grip = hands(bench)
        weapon = grip.get('weaponDrawn')
        felt_before = ingame.felt(grip)
        checks.check('hands start open and free', not state['right']['closed'] and not state['left']['closed'] and not state['right']['higgsDisabled'] and not state['left']['higgsDisabled'] and state['right']['holding'] == 0,
                     [state['left']['higgsDisabled'], state['right']['higgsDisabled'], state['right']['holding']])

        at(4.5)
        places = places_on_hair(bench, actor, 'right')
        x, y, _ = back_of_hand(bench, 'right')
        beside = [places[0][0] + y * NEAR_MISS, places[0][1] - x * NEAR_MISS, places[0][2]] if places else None
        checks.check('the hand is brought beside the hair', ingame.bring(bench, lambda: beside, ON_PALM), len(places))
        time.sleep(1.0)
        state, grip = hands(bench)
        checks.check('HIGGS keeps the hand while the palm is not pointed at hair', not state['right']['higgsDisabled'] and state['right']['palmTarget'] == 'none', [state['right']['higgsDisabled'], state['right']['palmTarget']])
        at(7.0)
        place = lay_palm_on_hair(bench, places, 'right', started + OPEN_UNTIL_MS / 1000 - 2.0)
        checks.check('the right palm is laid on hair', place is not None, [places.index(place) if place else None, len(places)])
        placed = ingame.wait_until(lambda: (lambda s: s['right']['strandsInReach'] > 0 and s['right']['higgsDisabled'])(hands(bench)[0]), 2)
        state, grip = hands(bench)
        checks.check('hair at the right hand is in reach', state['right']['strandsInReach'] > 0, state['right']['strandsInReach'])
        checks.check('an open hand on hair holds nothing', state['right']['holding'] == 0, state['right']['holding'])
        checks.check('HIGGS is kept from the hand over hair', bool(placed), state['right']['higgsDisabled'])
        checks.check('the palm is pointed at hair', state['right']['palmTarget'] == 'hair', state['right']['palmTarget'])
        checks.check('the other hand is taken from HIGGS only by its own palm', state['left']['higgsDisabled'] == (state['left']['palmTarget'] == 'hair'), [state['left']['higgsDisabled'], state['left']['palmTarget'], state['left']['strandsInReach']])

        before = player_position(bench)
        at(OPEN_UNTIL_MS / 1000 + 1.0)
        closed = ingame.wait_until(lambda: (lambda s: s['right']['closed'] and s['right']['holding'] > 0)(hands(bench)[0]), 5)
        state, grip = hands(bench)
        checks.check('the squeezed grip closes the hand and holds strands', bool(closed), [state['right']['closed'], state['right']['holding'], state['right']['palmTarget'], round(state['right']['nearestDistance'], 1)])
        drift = max(abs(a - b) for a, b in zip(before, player_position(bench)))
        checks.check('a character at the hand does not shove the player', drift <= MAXIMUM_PLAYER_DRIFT, round(drift, 2))
        felt_at_grab = ingame.felt(grip)
        checks.check('the controller vibrates on the grab', felt_at_grab['grabs'] > felt_before['grabs'] and felt_at_grab['pulsesSent'] > felt_before['pulsesSent'], [felt_before, felt_at_grab])
        held = bench.status().get('heldStrands') or []
        distances = [entry.get('distanceToTarget', 1e9) for entry in held]
        checks.check('held strands sit on the hand', bool(distances) and max(distances) <= MAXIMUM_REST_DISTANCE, [round(d, 2) for d in distances])
        checks.check('the weapon is left alone', grip.get('weaponDrawn') == weapon, grip.get('weaponDrawn'))

        at(PULL_START_MS / 1000 - 0.5)
        still = ingame.felt(hands(bench)[1])
        checks.check('a still hand that holds hair feels no pull', still['pulls'] == felt_before['pulls'], [felt_before['pulls'], still['pulls']])
        points = held_points(bench)

        at(FAR_START_MS / 1000 - 0.5)
        pulled = held_points(bench)
        followed = sorted(math.dist(pulled[key], points[key]) if key in pulled else 0.0 for key in points)
        checks.check('the held strands go with the pulling hand', bool(followed) and statistics.median(followed) >= MINIMUM_STRAND_FOLLOW, [round(f, 2) for f in followed])
        state, grip = hands(bench)
        checks.check('the grip holds while the hand moves', state['right']['closed'] and state['right']['holding'] > 0, [state['right']['closed'], state['right']['holding']])
        pose = [row for row in bench.query('poseCheck', actorFormID=actor) if row.get('dynamicBones', 0) > 0]
        displaced = max((row['maxSolvedFromRest'] for row in pose), default=0.0)
        checks.check('the pulled hair has left its animation pose', displaced >= MINIMUM_PULLED_DISPLACEMENT, round(displaced, 2))

        at(FAR_END_MS / 1000 + 2.0)
        state, grip = hands(bench)
        checks.check('a strand the hand has pulled out of reach is dropped', state['right']['holding'] == 0 and state['right']['dropped'], [state['right']['holding'], state['right']['dropped']])
        checks.check('the controller ticks as the strand is pulled taut', ingame.felt(grip)['pulls'] > felt_at_grab['pulls'], [felt_at_grab['pulls'], ingame.felt(grip)['pulls']])
        checks.check('the controller tells once that they slipped', ingame.felt(grip)['slips'] == felt_at_grab['slips'] + 1, [felt_at_grab['slips'], ingame.felt(grip)['slips']])
        checks.check('the grip stays closed and does not grab again', state['right']['closed'], state['right']['closed'])

        at(HOLD_UNTIL_MS / 1000 + 2.0)
        state, grip = hands(bench)
        checks.check('the released grip lets go and clears the drop', not state['right']['closed'] and state['right']['holding'] == 0 and not state['right']['dropped'], [state['right']['closed'], state['right']['holding'], state['right']['dropped']])

        at(HOLD_UNTIL_MS / 1000 + SETTLE_SECONDS)
        lay_palm_on_hair(bench, places_on_hair(bench, actor, 'left'), 'left', started + END_MS / 1000 - 3.0)
        moved = ingame.wait_until(lambda: (lambda s: s['left']['higgsDisabled'] and not s['right']['higgsDisabled'])(hands(bench)[0]), 2)
        state, grip = hands(bench)
        checks.check('HIGGS is handed back when a hand leaves the hair, and taken from the other hand on it', bool(moved),
                     [[state[side][key] for key in ('higgsDisabled', 'palmTarget', 'strandsInReach')] for side in ('left', 'right')])
    finally:
        if collision_off:
            bench.post('console', {'command': 'tcl'}, 10)
        if token:
            ingame.stop_tracked_sequence(bench, token)
        bench.set_settings(WindStrength=wind)
        bench.command('clearTestCrowd')

    time.sleep(4)
    state, grip = hands(bench)
    checks.check('HIGGS is free on both hands once the crowd is gone', not state['left']['higgsDisabled'] and not state['right']['higgsDisabled'], [state['left']['higgsDisabled'], state['right']['higgsDisabled']])
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
