"""World geometry contact test: the player is backed against a wall and the hair or cape must touch it.

    python tools/hair-tune/world_e2e.py [--port 8920]

Needs a running game with the devbench server answering, a save loaded in an interior where the player has simulated
hair or cloth and a wall or large object within a few hundred units, and you holding the game's lock. It turns
collision off (tcl) while it moves the player, and puts the player back afterwards. It checks:

  setting on   -> the feed gathers, and the solver holds world triangles
  against wall -> the player's claims report contacts with the world
  standing     -> the pool is not gathered again
  object off   -> disabling an object in reach takes its bodies from the pool, and enabling it restores them
  setting off  -> the solver holds no world triangles
Exit code 0 when every check passes.
"""

import argparse
import math
import os
import sys
import time

import ingame

PLAYER = 0x14
HEAD_GAPS = (8.0, 3.0, -2.0)  # game units left between the head and the wall, tried until something touches
ROOM = (60.0, 400.0)          # a wall nearer or farther than this is not used
WALLS_TRIED = 3
AZIMUTHS = range(0, 360, 15)
SETTLE_SECONDS = 4.0
CHANGE_SECONDS = 8.0   # the world drops or regains a toggled object's collision a few seconds late, longer in VR


def ray(bench, azimuth):
    bench.command('windProbe', actorFormID=PLAYER, azimuth=azimuth, elevations=[0], reach=ROOM[1])
    result = ingame.wait_until(lambda: (r := bench.query('windProbeResult')).get('pending') is False and r, 10, 0.1)
    return result['rays'][0] if result else None


def walls_in_reach(bench):
    """(distance, azimuth, reference) of the level rays that hit a placed object with room to back into, nearest first."""
    hits = []
    for azimuth in AZIMUTHS:
        hit = ray(bench, azimuth)
        if hit and hit['distance'] > ROOM[0] and hit['reference']:
            hits.append((hit['distance'], azimuth, hit['reference']))
    return sorted(hits)


def position_of_player(bench):
    bench.command('worldPool', actorFormID=PLAYER)
    result = ingame.wait_until(lambda: (r := bench.query('worldPoolResult')).get('pending') is False and r, 10, 0.1)
    x, y, z = result['centre']
    return [x, y, z - 64.0]


def papyrus(bench, reference, function, arguments):
    bench.post('papyrus', {'action': 'call', 'script': 'ObjectReference', 'function': function, 'self': {'form': hex(reference)},
                           'args': arguments}, 15)


def world_triangles(bench):
    return bench.status()['gpuContactWork']['worldTriangles']


def player_claims(bench):
    return [claim for claim in bench.status().get('claims', []) if claim.get('actorFormID') == PLAYER]


def world_contacts(bench):
    """How many merged contacts of the player's claims name the world rather than a collider or a surface."""
    player_claims(bench)  # the first status asks for the contact figures the next one returns
    time.sleep(0.5)
    count = 0
    for claim in player_claims(bench):
        world = claim['colliderCount'] + bench.status()['externalColliderSlots'] + claim['surfaceCount']
        count += sum(1 for row in claim['contacts'].get('detail', []) if row['collider'] == world and row['depth'] > 0)
    return count


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=int(os.environ.get('GSP_PORT', '8920')))
    args = parser.parse_args()

    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    disabled = 0
    start = None
    try:
        bench.set_settings(Enabled=True, CollisionEnabled=True, WorldGeometry=False)
        claimed = ingame.wait_until(lambda: len(player_claims(bench)), 30)
        if not checks.check('the player has simulated hair or cloth', bool(claimed), claimed):
            return checks.finish()
        checks.check('no world triangles with the setting off', world_triangles(bench) == 0, world_triangles(bench))

        bench.set_settings(WorldGeometry=True)
        fed = ingame.wait_until(lambda: world_triangles(bench), 10)
        checks.check('the solver holds world triangles with the setting on', bool(fed), bench.status().get('worldFeed'))

        walls = walls_in_reach(bench)
        if not checks.check('an object is in reach of the player', bool(walls), walls[:3]):
            return checks.finish()
        start = position_of_player(bench)
        bench.post('console', {'command': 'tcl'}, 10)
        touched, tried = 0, []
        # One wall per object, since some, such as doors, are keyframed and stay out of the pool.
        nearest = {hit[2]: hit for hit in reversed(walls)}

        def back_into(reference, gap):
            distance, azimuth, _ = nearest[reference]
            toward = (math.cos(math.radians(azimuth)), math.sin(math.radians(azimuth)))
            # The player faces away from the wall, so what hangs down the back meets it.
            papyrus(bench, PLAYER, 'SetAngle', [0.0, 0.0, math.degrees(math.atan2(-toward[0], -toward[1])) % 360.0])
            step = distance - gap
            papyrus(bench, PLAYER, 'SetPosition', [start[0] + toward[0] * step, start[1] + toward[1] * step, start[2]])
            time.sleep(SETTLE_SECONDS)

        for reference in list(nearest)[::-1][:WALLS_TRIED]:
            for gap in HEAD_GAPS:
                back_into(reference, gap)
                touched = world_contacts(bench)
                tried.append((hex(reference), gap, touched))
                if touched:
                    break
            if touched:
                break
        checks.check('the claims touch the world against a wall', touched > 0, [tried, bench.status()['worldFeed']])

        feed = bench.status()['worldFeed']
        time.sleep(5)
        later = bench.status()['worldFeed']
        checks.check('the pool is not gathered again while nothing moves', later['gathers'] - feed['gathers'] <= 2, [feed, later])

        def bodies():
            return bench.status()['worldFeed']['bodies']

        def toggled(reference, function, baseline=None, rising=True):
            papyrus(bench, reference, function, [False])
            time.sleep(3)
            if baseline is not None:
                ingame.wait_until(lambda: (bodies() > baseline) if rising else (bodies() < baseline), CHANGE_SECONDS)
            return bodies()

        before, without, after = 0, 0, 0
        # An object that stays out of the pool, such as a door, leaves the body count alone, so the next one is tried.
        for candidate in list(nearest)[::-1]:
            back_into(candidate, HEAD_GAPS[0])  # an object out of the pool's reach leaves the count alone too
            disabled = candidate
            toggled(candidate, 'Disable')
            before = toggled(candidate, 'Enable')  # gathered where the player now stands, as the next two are
            without = toggled(candidate, 'Disable', before, False)
            after = toggled(candidate, 'Enable', without, True)
            disabled = 0
            if without < before:
                break
        checks.check('disabling an object takes its bodies from the pool', without < before, [hex(candidate), before, without])
        # Other characters moving change the count by a body or two between gathers, so the object's return is its rise over the disabled count.
        checks.check('enabling it restores them', after > without, [without, after])

        bench.set_settings(WorldGeometry=False)
        checks.check('switching off empties the pool', bool(ingame.wait_until(lambda: world_triangles(bench) == 0, 10)))
        time.sleep(1)
        checks.check('no world contacts once off', world_contacts(bench) == 0)
    finally:
        if disabled:
            papyrus(bench, disabled, 'Enable', [False])
        if start:
            papyrus(bench, PLAYER, 'SetPosition', start)
            bench.post('console', {'command': 'tcl'}, 10)
        bench.set_settings(WorldGeometry=False)
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
