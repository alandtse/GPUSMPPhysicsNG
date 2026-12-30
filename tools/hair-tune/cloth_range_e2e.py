"""Test that a cape drawn from vertex cloth stays with its wearer when it is not simulated, and that drawn gear only concerns capes.

    python tools/hair-tune/cloth_range_e2e.py [--port 8920] [--cloak NAME]

Needs a running game with the plugin, a save in an open place loaded, devbench answering and the lock held. Two test characters
wear a cape, one near the camera and one past the simulation distance, and it checks:

  past the distance    -> the far cape is drawn from the engine's pose while the near one stays cloth
  back in range        -> the cape starts again on its wearer, who was moved in the meantime, and is no wider than it was
  a sheathed sword     -> put on, it restarts the cape that collides with it, but not the hair of a character without a cape

The settings it changes last for the session only and are put back.
"""

import argparse
import math
import sys
import time

import ingame

IRON_SWORD = '00012EB7'
APART = 600.0             # game units between the two characters
MOVED = 300.0             # game units the far one is moved while its cape is not simulated, under the 400 at which pins snap
MAXIMUM_GROWTH = 1.35     # a swinging cape may get this much larger; one left behind reaches across MOVED
CAPES_TIMEOUT = 40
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
    low, high = row['boundsMin'], row['boundsMax']
    return math.dist(low, high), math.dist([(a + b) / 2 for a, b in zip(low, high)][:2], place[:2])


def tokens_of(bench, actor):
    return sorted(claim['token'] for claim in bench.status()['claims'] if claim['actorFormID'] == actor)


def distance_part(bench, checks, near, far):
    camera = bench.post('camera', {'action': 'get'})
    distances = {actor: math.dist(place_of(bench, actor), [camera[key] for key in ('camX', 'camY', 'camZ')]) for actor in (near, far)}
    if not checks.setup('one character is much farther from the camera', distances[far] > distances[near] + APART / 3, distances):
        return
    size, gap = size_and_gap(bench, far)
    bench.set_settings(SimulationDistance=(distances[near] + distances[far]) / 2)
    time.sleep(1)
    drawing = {actor: cloth_of(bench, actor)['drawing'] for actor in (near, far)}
    checks.check('past the simulation distance a cape is left to the engine, a near one is not', drawing == {near: True, far: False}, drawing)

    x, y, _ = place_of(bench, far)
    away = [x - place_of(bench, near)[0], y - place_of(bench, near)[1]]
    length = math.hypot(*away) or 1.0
    for axis, value, change in zip('xy', (x, y), away):
        console(bench, f'{far:08X}.setpos {axis} {value + change / length * MOVED:.1f}')
    time.sleep(1)
    bench.set_settings(SimulationDistance=20000)
    ingame.wait_until(lambda: cloth_of(bench, far)['drawing'], 5, 0.05)
    back = [size_and_gap(bench, far) for _ in range(5)]
    checks.check('back in range it is cloth again, on its wearer', max(row[0] for row in back) < size * MAXIMUM_GROWTH and max(row[1] for row in back) < gap + size / 2,
                 {'size before': round(size), 'after': [round(row[0]) for row in back], 'gap before': round(gap), 'gap after': [round(row[1]) for row in back]})
    checks.check('it is drawn as cloth again', cloth_of(bench, far)['drawing'])


def gear_part(bench, checks, actor, label, restarts):
    """Puts a sword on the character, who has it sheathed, and sees whether its claims start over."""
    before = tokens_of(bench, actor)
    if not checks.setup(f'{label} is simulated', bool(before), hex(actor)):
        return
    console(bench, f'{actor:08X}.additem {IRON_SWORD} 1')
    console(bench, f'{actor:08X}.equipitem {IRON_SWORD}')
    changed = bool(ingame.wait_until(lambda: tokens_of(bench, actor) != before, SCAN_SECONDS))
    checks.check(f'a sheathed sword {"restarts" if restarts else "does not restart"} {label}', changed == restarts, [before, tokens_of(bench, actor)])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8920)
    parser.add_argument('--cloak', default='', help='part of the name of the cape to wear, as testCrowdCloaks lists it; the first one by default')
    args = parser.parse_args()
    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    ingame.clear_ui(bench)
    original = bench.query('settings')
    bench.set_settings(Enabled=True, CollisionEnabled=True, ClaimArmor=True, ClothMode=2, ClothDraw=True, SimulationDistance=20000)
    try:
        bench.command('clearTestCrowd')
        bench.command('setTestCrowdCloak', **({'name': args.cloak} if args.cloak else {'index': 0}))
        bench.command('spawnTestCrowd', count=2)
        ids = ingame.wait_until(lambda: [row['actorFormID'] for row in bench.query('testCrowdOutfit')], 20) or []
        if len(ids) == 2:
            near, far = ids
            x, y, _ = place_of(bench, near)
            scene = bench.post('inspect', {'kind': 'scene'})['position']
            player = [scene[axis] for axis in 'xy'] if isinstance(scene, dict) else scene[:2]
            length = math.dist((x, y), player) or 1.0
            for axis, value, start in zip('xy', (x, y), player):
                console(bench, f'{far:08X}.setpos {axis} {value + (value - start) / length * APART:.1f}')
        if checks.setup('two characters wear a cape run as cloth', len(ids) == 2 and bool(ingame.wait_until(lambda: all(cloth_of(bench, actor)['drawing'] for actor in ids), CAPES_TIMEOUT)), ids):
            time.sleep(4)
            distance_part(bench, checks, near, far)
            gear_part(bench, checks, near, 'the cape', True)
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
        bench.set_settings(**{key: original[key] for key in ('Enabled', 'CollisionEnabled', 'ClaimArmor', 'ClothMode', 'ClothDraw', 'SimulationDistance')})
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
