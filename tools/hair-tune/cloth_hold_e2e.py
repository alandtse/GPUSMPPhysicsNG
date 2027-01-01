"""Test that a cape drawn from vertex cloth goes with the hand that holds it, and falls back when it is let go.

    python tools/hair-tune/cloth_hold_e2e.py [--port 8920] [--cloak NAME]

Needs a running game with the plugin, a save in an open place loaded, devbench answering and the lock held. A test character
wears a cape run as cloth, its cape is held through the holdStrand command, which stands in for a hand, and it checks:

  held       -> the hand takes particles, they stay in it, and the cape reaches to where the hand is
  let go     -> nothing is held any more and the cape hangs where it did

The settings it changes last for the session only and are put back.
"""

import argparse
import math
import sys
import time

import ingame

PULL = 45.0            # game units the hand goes away from the character
SHORT = 2.0            # how far short of the hand the edge of the cape may stay
AWAY = 3.0             # the farthest a held particle may be from its place in the hand
BACK = 15.0            # how much farther out than before the cape may hang once let go
CAPES_TIMEOUT = 40
HOLD_SECONDS = 3
FALL_SECONDS = 5


def cloth_of(bench, actor):
    """The character's cape in the cloth status with its particles sampled, or None."""
    bench.query('clothStatus')  # asks for the sample the next frame takes
    time.sleep(0.1)
    return next((row for row in bench.query('clothStatus')['instances'] if row['actor'] == actor and row['healthy'] and row['sampled']), None)


def along(point, place, way):
    """How far a point is from the character along a level direction."""
    return sum((at - start) * step for at, start, step in zip(point, place, way))


def reach(row, place, way):
    """How far the box around the cape reaches from the character along a level direction."""
    return along([(row['boundsMax'] if step > 0 else row['boundsMin'])[axis] for axis, step in enumerate(way)], place, way)


def hold_part(bench, checks, actor):
    row = cloth_of(bench, actor)
    place = [ingame.papyrus(bench, 'ObjectReference', f'GetPosition{axis}', {'form': hex(actor)}, member=True) for axis in 'XY']
    middle = [(low + high) / 2 - at for low, high, at in zip(row['boundsMin'], row['boundsMax'], place)]
    way = [part / math.hypot(*middle) for part in middle]
    hung = reach(row, place, way)
    bench.command('holdStrand', actorFormID=actor, token=row['token'], count=1, offset=[way[0] * PULL, way[1] * PULL, 0.0])
    time.sleep(HOLD_SECONDS)
    row = cloth_of(bench, actor)
    hand = [along(strand['target'], place, way) for strand in bench.status()['heldStrands']]
    checks.check('the hand takes particles of the cape', row is not None and row['held'] > 0, row and row['held'])
    checks.check('they stay in the hand', row is not None and row['heldAway'] <= AWAY, row and round(row['heldAway'], 2))
    checks.check('the cape reaches to where the hand is', row is not None and bool(hand) and reach(row, place, way) >= hand[0] - SHORT,
                 [round(hung), row and round(reach(row, place, way)), [round(at) for at in hand]])
    bench.command('holdStrand', enabled=False)
    time.sleep(FALL_SECONDS)
    row = cloth_of(bench, actor)
    checks.check('let go, nothing is held and the cape hangs where it did', row is not None and row['held'] == 0 and reach(row, place, way) <= hung + BACK,
                 row and [row['held'], round(reach(row, place, way))])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8920)
    parser.add_argument('--cloak', default='', help='part of the name of the cape to wear, as testCrowdCloaks lists it; the first one by default')
    args = parser.parse_args()
    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    ingame.clear_ui(bench)
    original = bench.query('settings')
    wanted = {'Enabled': True, 'CollisionEnabled': True, 'ClaimArmor': True, 'ClothMode': 2, 'WindStrength': 0.0}
    bench.set_settings(**wanted)
    try:
        bench.command('clearTestCrowd')
        bench.command('setTestCrowdCloak', **({'name': args.cloak} if args.cloak else {'index': 0}))
        bench.command('spawnTestCrowd', count=1)
        crowd = ingame.wait_until(lambda: [row['actorFormID'] for row in bench.query('testCrowdOutfit')], 20)
        if checks.setup('a character wears a cape run as cloth', bool(crowd) and bool(ingame.wait_until(lambda: cloth_of(bench, crowd[0])['drawing'], CAPES_TIMEOUT))):
            time.sleep(4)
            hold_part(bench, checks, crowd[0])
    finally:
        bench.command('holdStrand', enabled=False)
        bench.command('setTestCrowdCloak', index=-1)
        bench.command('clearTestCrowd')
        bench.set_settings(**{key: original[key] for key in wanted if key in original})
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
