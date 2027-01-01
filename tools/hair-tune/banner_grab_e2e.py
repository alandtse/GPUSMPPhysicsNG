"""VR banner grab test with injected controllers: no headset and no person needed.

    python tools/hair-tune/banner_grab_e2e.py [--port 8921] [--cell WhiterunDragonsreach]

Needs a running VR game with Banner Physics and an hdtSMP64 that lists its strands, the devbench server answering, a save
loaded and you holding the VR lock. It goes to a cell with banners and moves the player so that a banner lies at the right
palm, first with the bone Banner Physics names and then halfway between four of its bones, and checks for both:

  open hand on the banner -> HIGGS is kept from the hand
  grip squeezed           -> the banner is held, by the bone or by the cloth between the bones, and the status names it
  hand moved while held   -> the banner follows the hand and is not dropped
  grip released           -> nothing held
  taken, let go           -> felt in the controller, and so is the pull when the banner trails the hand

Exit code 0 when every check passes, 3 when no banner could be brought to the hand.
"""

import argparse
import math
import sys
import time

import grab_e2e
import ingame

PALM = (0.0, -5.0, 8.0)  # between the palm and the curled fingers, in the hand's frame
PULL_RIGHT = (0.55, 1.2, -0.35)  # about 24 units from the rest position
CLOSE_MS = 16000
PULL_START_MS = 19000
PULL_END_MS = 20000
OPEN_MS = 24000
END_MS = 27000
MINIMUM_FOLLOW = 10.0  # game units the held place must move with the hand
MAXIMUM_HOLD_DISTANCE = 5.0  # game units what is held may be from a hand at rest; a banner pulled sideways may trail farther
SLACK = 4.0  # game units a held banner may trail a hand at rest without a pull being felt


def right_hand(t):
    fraction = min(max((t - PULL_START_MS) / (PULL_END_MS - PULL_START_MS), 0.0), 1.0)
    return tuple(a + (b - a) * fraction for a, b in zip(grab_e2e.REST_RIGHT, PULL_RIGHT)), CLOSE_MS <= t < OPEN_MS


def banners(bench):
    rows = bench.post('inspect', {'kind': 'bannerphysics'}).get('banners', [])
    return {row['ref']: row['bottomCenter'] for row in rows if any(row['bottomCenter'])}


def lowest_cell(bench, name):
    """Where the four bones round the lowest cell of a banner are, as the game draws them."""
    nodes = bench.query('nodeWorld', actorFormID=int(name, 16), contains='BP_FSMP_')['nodes']
    bones = {tuple(map(int, node['name'].split('_')[2:4])): node['position'] for node in nodes}
    rows, columns = (sorted(set(numbers)) for numbers in zip(*bones))
    rows.sort(key=lambda row: bones[row, columns[0]][2])
    return [bones[row, column] for row in rows[:2] for column in columns[:2]]


def grab(bench, checks, where, place, cloth):
    """Brings the place of a banner that place() gives to the right palm, closes the hand on it, pulls and lets go. cloth: there is no bone in reach there."""
    token = ingame.start_tracked_sequence(bench, ingame.tracked_frames(END_MS, grab_e2e.left_hand, right_hand), 'banner-grab-e2e')
    started = time.time()

    def at(milliseconds):
        time.sleep(max(0.0, started + milliseconds / 1000 - time.time()))

    def state():
        rows, grip = grab_e2e.hands(bench)
        return rows['right'], ingame.felt(grip)

    def ready():
        gap = ingame.gap_to(bench, place, PALM)
        if math.hypot(*gap) > 1.5:
            ingame.move_player(bench, gap)
            time.sleep(0.8)
        return math.hypot(*ingame.gap_to(bench, place, PALM)) <= ingame.CLOSE and (state()[0]['strandsInReach'] > 0) != cloth

    try:
        at(2500)
        # The hand pushes the banner aside as it comes, so a place out of reach is tried again before that counts as a fault.
        reached = bool(ingame.wait_until(lambda: ready() and state()[0]['clothInReach'] == cloth, CLOSE_MS / 1000 - 6) or ingame.wait_until(ready, 1))
        row, felt_before = state()
        if not checks.setup(f'a banner lies at the hand {where}', reached, [row['strandsInReach'], row['clothInReach'], round(row['nearestDistance'], 1), bench.status()['grip'].get('higgsCast')]):
            return
        checks.check(f'the banner is in reach {where}', row['clothInReach'] == cloth)
        checks.check(f'HIGGS is kept from the hand {where}', row['higgsDisabled'])
        at(CLOSE_MS + 1500)
        row = state()[0]
        checks.check(f'the squeezed grip holds the banner {where}', row['holding'] > 0 and 'banner' in row['held'] and row['holdingCloth'] == cloth and row['holdDistance'] <= MAXIMUM_HOLD_DISTANCE,
                     [row['holding'], row['held'], row['holdingCloth'], round(row['holdDistance'], 1)])
        before, hand_before = place(), ingame.hand_point(bench, PALM)
        at(PULL_END_MS + 2000)
        row = state()[0]
        trails = row['holdDistance']
        moved, hand_moved = math.dist(place(), before), math.dist(ingame.hand_point(bench, PALM), hand_before)
        checks.check(f'the banner stays held {where} while the hand moves', row['holding'] > 0 and not row['dropped'], [row['holding'], row['dropped'], round(trails, 1)])
        checks.check(f'the banner follows the hand {where}', moved >= MINIMUM_FOLLOW, [round(moved, 1), 'hand', round(hand_moved, 1)])
        at(OPEN_MS + 1000)
        row, felt_after = state()
        checks.check(f'the opened hand lets the banner go {where}', row['holding'] == 0 and row['held'] == '', [row['holding'], row['held']])
        gave = {kind: felt_after[kind] - felt_before[kind] for kind in ('grabs', 'pulls', 'releases')}
        checks.check(f'taking, pulling and letting go are felt {where}', gave['grabs'] == 1 and (gave['pulls'] > 0 or trails <= SLACK) and gave['releases'] == 1, gave)
    finally:
        ingame.stop_tracked_sequence(bench, token)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8921)
    parser.add_argument('--cell', default='WhiterunDragonsreach')
    args = parser.parse_args()
    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    if not ingame.runs_fast_enough(bench, checks):
        return checks.finish()
    bench.set_settings(Enabled=True, BodyContacts=True, GrabStrands=True)
    bench.post('console', {'command': f'coc {args.cell}'})
    time.sleep(2)  # until the load begins, the banners of the place left behind are listed
    if not ingame.wait_until(lambda: bool(banners(bench)), 40, 1.0):
        checks.setup('banners are loaded', False, args.cell)
        return checks.finish()
    time.sleep(3)
    start = ingame.hand_point(bench, PALM)
    name = min(banners(bench).items(), key=lambda row: math.dist(row[1], start))[0]
    bench.post('console', {'command': 'tcl'})
    try:
        grab(bench, checks, 'at a bone', lambda: banners(bench)[name], False)
        grab(bench, checks, 'between its bones', lambda: [sum(axis) / 4 for axis in zip(*lowest_cell(bench, name))], True)
    finally:
        bench.post('console', {'command': 'tcl'})
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
