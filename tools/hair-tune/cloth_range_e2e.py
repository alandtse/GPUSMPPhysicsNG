"""Test that a cape drawn from vertex cloth stays with its wearer when it is not simulated, and that drawn gear only concerns capes.

    python tools/hair-tune/cloth_range_e2e.py [--port 8920] [--cloak NAME]

Needs a running game with the plugin, a save in an open place loaded, devbench answering and the lock held. Rows of test
characters wear a cape, the front row near the camera and the back row past the simulation distance, and it checks:

  past the distance    -> the far cape is drawn from the engine's pose while the near one stays cloth
  back in range        -> the cape starts again on its wearer, who was moved along the row in the meantime, and is no wider than it was
  a sheathed sword     -> put on, it restarts the cape that collides with it, but not the hair of a character without a cape

The settings it changes last for the session only and are put back.
"""

import argparse
import math
import sys
import time

import ingame

IRON_SWORD = '00012EB7'
CROWD = 20                # four full rows
APART = 150.0             # game units the farthest character must be beyond the nearest, from the camera
MOVED = (200.0, 380.0)    # game units the far one is moved while its cape is not simulated, under the 400 at which pins snap
BESIDE = 40.0             # game units it stops short of the character already standing there
MAXIMUM_GROWTH = 1.35     # a swinging cape may get this much larger; one left behind reaches across MOVED
CAPES_TIMEOUT = 40
SETTLE_SECONDS = 6        # claims unchanged for this long have settled
SETTLE_TIMEOUT = 20
NO_CLOTH = 1e6            # size and gap of a cape that has no healthy sampled cloth
SCAN_SECONDS = 12         # longer than the plugin waits between its checks of what an idle character wears


def console(bench, command):
    bench.post('console', {'command': command})


def cloth_of(bench, actor):
    """The character's cape in the cloth status with its particles sampled, or None."""
    bench.query('clothStatus')  # asks for the sample the next frame takes
    time.sleep(0.1)
    return next((row for row in bench.query('clothStatus')['instances'] if row['actor'] == actor and row['healthy'] and row['sampled']), None)


def place_of(bench, actor):
    return [ingame.papyrus(bench, 'ObjectReference', f'GetPosition{axis}', {'form': hex(actor)}, member=True) for axis in 'XYZ']


def size_and_gap(bench, actor):
    """How large the box around the cape's particles is, and how far its middle is from the character over the ground."""
    row, place = cloth_of(bench, actor), place_of(bench, actor)
    if not row:
        return NO_CLOTH, NO_CLOTH
    low, high = row['boundsMin'], row['boundsMax']
    return math.dist(low, high), math.dist([(a + b) / 2 for a, b in zip(low, high)][:2], place[:2])


def tokens_of(bench, actor):
    return sorted(claim['token'] for claim in bench.status()['claims'] if claim['actorFormID'] == actor)


def distance_part(bench, checks, ids):
    camera = bench.post('camera', {'action': 'get'})
    places = {actor: place_of(bench, actor) for actor in ids}
    distances = {actor: math.dist(place, [camera[key] for key in ('camX', 'camY', 'camZ')]) for actor, place in places.items()}
    near, far = min(ids, key=distances.get), max(ids, key=distances.get)
    limit = (distances[near] + distances[far]) / 2
    spots = {actor: math.dist(place, places[far]) for actor, place in places.items() if distances[actor] > limit}
    spot = max((actor for actor, moved in spots.items() if MOVED[0] < moved < MOVED[1]), key=spots.get, default=None)
    if not checks.setup('one character is much farther from the camera, with room to move along the row', distances[far] > distances[near] + APART and spot is not None,
                        [round(distances[near]), round(distances[far]), sorted(round(moved) for moved in spots.values())]):
        return
    size, gap = size_and_gap(bench, far)
    bench.set_settings(SimulationDistance=limit)
    time.sleep(1)
    drawing = {actor: cloth_of(bench, actor)['drawing'] for actor in (near, far)}
    checks.check('past the simulation distance a cape is left to the engine, a near one is not', drawing == {near: True, far: False}, drawing)

    share = 1 - BESIDE / spots[spot]
    for axis, start, end in zip('xyz', places[far], places[spot]):
        console(bench, f'{far:08X}.setpos {axis} {start + (end - start) * share:.1f}')
    time.sleep(1)
    moved = math.dist(place_of(bench, far), places[far])
    if not checks.setup('the far character was moved', moved > MOVED[0] - BESIDE, round(moved)):
        return
    bench.set_settings(SimulationDistance=20000)
    if not checks.check('back in range it is drawn as cloth again', bool(ingame.wait_until(lambda: cloth_of(bench, far)['drawing'], 5, 0.05))):
        return
    back = [size_and_gap(bench, far) for _ in range(5)]
    checks.check('it starts again on its wearer', max(row[0] for row in back) < size * MAXIMUM_GROWTH and max(row[1] for row in back) < gap + size / 2,
                 {'size before': round(size), 'after': [round(row[0]) for row in back], 'gap before': round(gap), 'gap after': [round(row[1]) for row in back]})


def steady_tokens(bench, actor):
    """The character's claims once they have stopped changing."""
    tokens, since, end = None, time.time(), time.time() + SETTLE_TIMEOUT
    while time.time() < end and time.time() - since < SETTLE_SECONDS:
        now = tokens_of(bench, actor)
        if now != tokens:
            tokens, since = now, time.time()
        time.sleep(0.2)
    return tokens


def gear_part(bench, checks, actor, label, restarts):
    """Puts a sheathed sword on the character for the second time: the first item it is given makes the game rebuild its body, which restarts every claim."""
    console(bench, f'{actor:08X}.additem {IRON_SWORD} 1')
    for command in ('equipitem', 'unequipitem'):
        console(bench, f'{actor:08X}.{command} {IRON_SWORD}')
        before = steady_tokens(bench, actor)
    if not checks.setup(f'{label} is simulated', bool(before), hex(actor)):
        return
    console(bench, f'{actor:08X}.equipitem {IRON_SWORD}')
    started = ingame.wait_until(lambda: (now := tokens_of(bench, actor)) and not set(now) & set(before), SCAN_SECONDS)
    worn = ingame.papyrus(bench, 'Actor', 'IsEquipped', {'form': hex(actor)}, [{'form': '0x' + IRON_SWORD}], member=True)
    if checks.setup(f'the character of {label} wears the sword', worn is True, worn):
        checks.check(f'a sheathed sword {"restarts" if restarts else "does not restart"} {label}', bool(started) == restarts, [before, tokens_of(bench, actor)])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8920)
    parser.add_argument('--cloak', default='', help='part of the name of the cape to wear, as testCrowdCloaks lists it; the first one by default')
    args = parser.parse_args()
    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    ingame.clear_ui(bench)
    original = bench.query('settings')
    wanted = {'Enabled': True, 'CollisionEnabled': True, 'ClaimArmor': True, 'ClothMode': 2, 'SimulationDistance': 20000, 'MaxClaims': 256, 'MaxSimulatedClaims': 256}
    bench.set_settings(**wanted)
    try:
        bench.command('clearTestCrowd')
        bench.command('setTestCrowdCloak', **({'name': args.cloak} if args.cloak else {'index': 0}))
        bench.command('spawnTestCrowd', count=CROWD)
        crowd = lambda: [row['actorFormID'] for row in bench.query('testCrowdOutfit')]
        ingame.wait_until(lambda: len(crowd()) == CROWD, 20)
        ids = crowd()
        if checks.setup(f'{CROWD} characters wear a cape run as cloth', len(ids) == CROWD and bool(ingame.wait_until(lambda: all(cloth_of(bench, actor)['drawing'] for actor in ids), CAPES_TIMEOUT)), len(ids)):
            time.sleep(4)
            distance_part(bench, checks, ids)
            gear_part(bench, checks, ids[0], 'the cape', True)
        bench.command('clearTestCrowd')
        bench.command('setTestCrowdCloak', index=-1)
        bench.command('spawnTestCrowd', count=1)
        hair = ingame.wait_until(lambda: [claim['actorFormID'] for claim in bench.status()['claims'] if claim['actorFormID'] >= ingame.SPAWNED_FORM_FIRST and claim['actorFormID'] not in ids], CAPES_TIMEOUT)
        time.sleep(SCAN_SECONDS / 2)
        if checks.setup('a character without a cape has simulated hair', bool(hair)):
            gear_part(bench, checks, hair[0], 'hair without a cape', False)
    finally:
        bench.command('setTestCrowdCloak', index=-1)
        bench.command('clearTestCrowd')
        bench.set_settings(**{key: original[key] for key in wanted if key in original})
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
