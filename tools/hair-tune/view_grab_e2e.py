"""Test of taking hold of hair with the Activate key in flat Skyrim, with the key pressed through devbench.

    python tools/hair-tune/view_grab_e2e.py [--port 8920]

Needs a running SE or AE game with the devbench server answering, a save loaded, and you holding the SE lock. Activate must
be on its default key, E. The script spawns a frozen test character, moves its hair into the player's view and checks:

  view beside the hair, key held     -> nothing is held
  key held on the hair               -> strands of a visible mesh are held, and neither the hold nor the release talks to the character
  view turned while held             -> the held points go with the view
  next press                         -> lets go, and the game is not given it
  key held on an item on the ground  -> the game's own grab still takes the item, and the next press drops it
  short press on the hair, at last   -> nothing is held, and the character is talked to

The hold is tried in first and in third person. Exit code 0 when every check passes. A character that is still being talked to
at the end is left standing.
"""

import argparse
import math
import statistics
import sys
import time

import ingame

KEY = 'e'
OWNER = 'view-grab-e2e'
DIALOGUE = 'Dialogue Menu'
HOLD_SECONDS = 1.0             # longer than the plugin waits on a person (0.5) and the game on an object (0.2)
TALK_SECONDS = 5.0
SETTLE_SECONDS = 1.5           # for the hair of a moved character to stop swinging
BESIDE = 100.0                 # game units between the hair and the view: far enough that the game's own reach misses the character too
TURN_DEGREES = 5.0             # 7 units at the distance the hair is placed, 80
MINIMUM_STRAND_FOLLOW = 2.0    # game units half of the held points must go with the view as it turns; hair at its full length lags behind
ITEM = '00012E4D'              # an iron helmet, which rolls less than most
ITEM_AWAY = 70.0
ITEM_DROP = 40.0               # game units over the player's feet the item is let fall from


def view(bench):
    grip = bench.status().get('grip', {})
    return next(hand for hand in grip['hands'] if hand['hand'] == 'right')


def held_points(bench):
    return {(entry['token'], entry['bone']): entry['position'] for entry in bench.status().get('heldStrands') or [] if 'position' in entry}


def press(bench, seconds):
    """Holds the key, as the game would see a person do it, and returns how the view stood just before it was let go."""
    bench.post('input', {'device': 'keyboard', 'action': 'down', 'key': KEY, 'owner': OWNER, 'maxHoldMs': int(seconds * 1000) + 3000})
    time.sleep(seconds)
    state = view(bench)
    bench.post('input', {'device': 'keyboard', 'action': 'up', 'key': KEY, 'owner': OWNER})
    time.sleep(0.4)
    return [state[key] for key in ('holding', 'closed', 'palmTarget', 'strandsInReach', 'nearestDistance')]


def angle(bench, axis):
    return ingame.papyrus(bench, 'ObjectReference', f'GetAngle{axis}', '0x14', member=True)


def turn(bench, axis, degrees):
    bench.post('console', {'command': f'player.setangle {axis} {degrees:.3f}'})


def talks(bench):
    """Whether a conversation begins; its menu can open seconds after the press."""
    return bool(ingame.wait_until(lambda: DIALOGUE in bench.post('menu', {'action': 'list'}, 15).get('openMenus', []), TALK_SECONDS, 0.3))


def end_talk(bench):
    """Ends a conversation; true once none is going on."""
    def over():
        if DIALOGUE not in bench.post('menu', {'action': 'list'}, 15).get('openMenus', []):
            return True
        bench.post('menu', {'action': 'close', 'name': DIALOGUE}, 15)
        return False
    return bool(ingame.wait_until(over, 10, 1.0))


def place_hair(bench, away=0.0):
    """Moves the character's hair to the view, twice: after a far move the hair still swings, so the first place is off."""
    placed = bench.place_hair_at_hand('right', away=away)
    time.sleep(SETTLE_SECONDS)
    placed = placed and bench.place_hair_at_hand('right', away=away)
    time.sleep(SETTLE_SECONDS)
    return placed


def check_hold(bench, checks, pov):
    bench.post('camera', {'action': 'setPov', 'pov': pov})
    time.sleep(1.0)

    checks.setup(f'{pov} person: the hair is beside the view', place_hair(bench, BESIDE))
    down = press(bench, HOLD_SECONDS)
    checks.check(f'{pov} person: a key held beside the hair takes nothing', view(bench)['holding'] == 0 and not view(bench)['closed'], down)
    checks.setup(f'{pov} person: no conversation is going on', not talks(bench))

    checks.setup(f'{pov} person: the hair is in the view', place_hair(bench))
    down = press(bench, HOLD_SECONDS)
    state = view(bench)
    if not checks.check(f'{pov} person: a held key takes the hair, and it stays held after the key is let go', state['holding'] > 0 and state['closed'], [down, state['holding'], state['held']]):
        return
    shown = {claim['file']: claim['shown'] for claim in bench.status()['claims'] if claim['shown'] is not None}
    bodies = [seen for file, seen in shown.items() if 'collision' in file.lower()]
    checks.check(f'{pov} person: what is held shows on a mesh, and a body that only collides is left out', shown.get(state['held']) is True and not any(bodies), shown)
    checks.check(f'{pov} person: taking hair does not talk to the character', not talks(bench))

    before, yaw = held_points(bench), angle(bench, 'Z')
    turn(bench, 'z', yaw + TURN_DEGREES)
    time.sleep(1.0)
    after, state = held_points(bench), view(bench)
    moved = sorted(math.dist(after[key], before[key]) if key in after else 0.0 for key in before)
    checks.check(f'{pov} person: the held hair goes with the view', bool(moved) and statistics.median(moved) >= MINIMUM_STRAND_FOLLOW and state['holding'] > 0, [[round(m, 1) for m in moved], state['holding'], round(state['holdDistance'], 2)])
    turn(bench, 'z', yaw)
    time.sleep(0.5)

    press(bench, 0.1)
    state = view(bench)
    checks.check(f'{pov} person: the next press lets go and does not talk to the character', state['holding'] == 0 and not state['closed'] and not talks(bench), [state['holding'], state['closed']])


def check_short_press(bench, checks):
    checks.setup('the hair is in the view', place_hair(bench))
    down = press(bench, 0.1)
    checks.check('a short press takes nothing and talks to the character', view(bench)['holding'] == 0 and talks(bench), down)


def grabbed(bench):
    return bench.post('papyrus', {'action': 'call', 'script': 'Game', 'function': 'GetPlayerGrabbedRef', 'args': []}).get('returned') or None


def level_spot(bench):
    """A place ITEM_AWAY from the player with the floor at the player's height around it, so the item does not roll off; None without one."""
    x, y, z = (ingame.papyrus(bench, 'ObjectReference', f'GetPosition{axis}', '0x14', member=True) for axis in 'XYZ')
    for step in range(12):
        heading = 2.0 * math.pi * step / 12
        rays = [[x + math.sin(heading) * away, y + math.cos(heading) * away, z + ITEM_DROP] for away in (ITEM_AWAY - 25.0, ITEM_AWAY, ITEM_AWAY + 25.0)]
        hits = bench.post('inspect', {'kind': 'ray', 'rays': [ray + [ray[0], ray[1], z - 60.0] for ray in rays]})['rays']
        if all(hit['hit'] and abs(hit['point'][2] - z) < 6.0 for hit in hits):
            return rays[1]
    return None


def check_item(bench, checks):
    """The game's own grab, with the plugin's hook in its way."""
    bench.post('camera', {'action': 'setPov', 'pov': 'first'})
    pitch = angle(bench, 'X')
    camera, yaw = bench.post('camera', {'action': 'get'}), angle(bench, 'Z')
    spot = level_spot(bench)
    if not checks.setup('there is level floor beside the player', spot is not None):
        return
    item = ingame.papyrus(bench, 'ObjectReference', 'PlaceAtMe', '0x14', [{'form': ITEM}, 1, False, True], member=True)  # disabled, as the player's body would throw it
    item = item.get('formId', item.get('form')) if isinstance(item, dict) else item
    if not checks.setup('an item is placed', bool(item), item):
        return
    ingame.papyrus(bench, 'ObjectReference', 'SetPosition', item, spot, member=True)
    ingame.papyrus(bench, 'ObjectReference', 'Enable', item, [False], member=True)
    time.sleep(2.5)
    place = [ingame.papyrus(bench, 'ObjectReference', f'GetPosition{axis}', item, member=True) for axis in 'XYZ']
    aside, ahead, down = place[0] - camera['camX'], place[1] - camera['camY'], camera['camZ'] - place[2]
    turn(bench, 'z', math.degrees(math.atan2(aside, ahead)))
    turn(bench, 'x', math.degrees(math.atan2(down - 3.0, math.hypot(aside, ahead))))
    time.sleep(1.0)
    press(bench, HOLD_SECONDS)
    held = grabbed(bench)
    checks.check('the game still takes an item from the ground', held is not None and view(bench)['holding'] == 0, held)
    press(bench, 0.1)
    checks.check('the next press drops the item', grabbed(bench) is None, grabbed(bench))
    turn(bench, 'x', pitch)
    turn(bench, 'z', yaw)
    ingame.papyrus(bench, 'ObjectReference', 'Delete', item, member=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8920)
    args = parser.parse_args()

    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    if not checks.setup('the game is flat Skyrim', not bench.post('inspect', {'kind': 'state'}).get('vr')) or not ingame.runs_fast_enough(bench, checks):
        return checks.finish()
    wind = bench.query('settings')['WindStrength']
    try:
        ingame.clear_ui(bench)
        bench.set_settings(Enabled=True, CollisionEnabled=True, BodyContacts=True, GrabStrands=True, WindStrength=0.0)
        check_item(bench, checks)
        bench.command('spawnTestCrowd', count=1)
        outfit = ingame.wait_until(lambda: bench.query('testCrowdOutfit'), 60)
        if not checks.setup('a test character stands', bool(outfit)):
            return checks.finish()
        time.sleep(3)
        for pov in ('first', 'third'):
            check_hold(bench, checks, pov)
        check_short_press(bench, checks)
    finally:
        bench.post('input', {'device': 'keyboard', 'action': 'releaseAll', 'owner': OWNER})
        bench.set_settings(WindStrength=wind)
        bench.post('camera', {'action': 'setPov', 'pov': 'first'})
        end_talk(bench)
        bench.command('clearTestCrowd')
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
