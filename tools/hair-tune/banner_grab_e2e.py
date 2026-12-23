"""VR banner grab test with injected controllers: no headset and no person needed.

    python tools/hair-tune/banner_grab_e2e.py [--port 8921] [--cell WhiterunDragonsreach]

Needs a running VR game with Banner Physics and an hdtSMP64 that lists its strands, the devbench server answering, a save
loaded and you holding the VR lock. It goes to a cell with banners, moves the player so a banner's lower edge lies at the
right palm and checks:

  grip squeezed          -> the banner is held, and the status names it
  hand moved while held  -> the banner follows the hand and is not dropped
  grip released          -> nothing held

Exit code 0 when every check passes, 3 when no banner could be brought to the hand.
"""

import argparse
import math
import sys
import time

import grab_e2e
import ingame

HAND_NODE = 'NPC R Hand [RHnd]'
PALM = (0.0, -5.0, 8.0)  # between the palm and the curled fingers, in the hand's frame
PULL_RIGHT = (0.55, 1.2, -0.35)  # about 24 units from the rest position
CLOSE_MS = 16000
PULL_START_MS = 19000
PULL_END_MS = 20000
OPEN_MS = 24000
END_MS = 27000
MINIMUM_FOLLOW = 10.0  # game units the lower edge must move with the hand


def right_hand(t):
    fraction = min(max((t - PULL_START_MS) / (PULL_END_MS - PULL_START_MS), 0.0), 1.0)
    return tuple(a + (b - a) * fraction for a, b in zip(grab_e2e.REST_RIGHT, PULL_RIGHT)), CLOSE_MS <= t < OPEN_MS


def banners(bench):
    rows = bench.post('inspect', {'kind': 'bannerphysics'}).get('banners', [])
    return {row['ref']: row['bottomCenter'] for row in rows if any(row['bottomCenter'])}


def palm(bench):
    node = bench.query('nodeWorld', actorFormID=0x14, contains=HAND_NODE)['nodes'][0]
    return [p + sum(r * o for r, o in zip(row, PALM)) for p, row in zip(node['position'], node['rotation'])]


def move_player(bench, delta):
    position = bench.post('inspect', {'kind': 'scene'})['position']
    values = [position[axis] for axis in 'xyz'] if isinstance(position, dict) else position
    for axis, value, change in zip('xyz', values, delta):
        bench.post('console', {'command': f'player.setpos {axis} {value + change:.2f}'})


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8921)
    parser.add_argument('--cell', default='WhiterunDragonsreach')
    args = parser.parse_args()
    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    bench.set_settings(Enabled=True, BodyContacts=True, GrabStrands=True)
    bench.post('console', {'command': f'coc {args.cell}'})
    if not ingame.wait_until(lambda: bool(banners(bench)), 40, 1.0):
        checks.setup('banners are loaded', False, args.cell)
        return checks.finish()
    time.sleep(3)
    bench.post('console', {'command': 'tcl'})
    token = ingame.start_tracked_sequence(bench, ingame.tracked_frames(END_MS, grab_e2e.left_hand, right_hand), 'banner-grab-e2e')
    started = time.time()

    def at(milliseconds):
        time.sleep(max(0.0, started + milliseconds / 1000 - time.time()))

    def state():
        return grab_e2e.hands(bench)[0]['right']

    try:
        at(2500)
        start = palm(bench)
        name = min(banners(bench).items(), key=lambda row: math.dist(row[1], start))[0]
        ready = False
        while not ready and time.time() < started + CLOSE_MS / 1000 - 1.5:
            hand, edge = palm(bench), banners(bench)[name]
            if math.dist(hand, edge) > 1.5:
                move_player(bench, [e - h for e, h in zip(edge, hand)])
            time.sleep(0.8)
            ready = state()['strandsInReach'] > 0
        checks.setup('a banner lies at the hand', ready, [name, round(math.dist(palm(bench), banners(bench)[name]), 1), bench.status()['grip'].get('higgsCast')])
        if not ready:
            return checks.finish()
        checks.check('HIGGS is kept from the hand over the banner', state()['higgsDisabled'])
        at(CLOSE_MS + 1500)
        row = state()
        checks.check('the squeezed grip holds the banner', row['holding'] > 0 and 'banner' in row['held'], [row['holding'], row['held']])
        before = banners(bench)[name]
        hand_before = palm(bench)
        at(PULL_END_MS + 2000)
        row = state()
        moved, hand_moved = math.dist(banners(bench)[name], before), math.dist(palm(bench), hand_before)
        checks.check('the banner stays held while the hand moves', row['holding'] > 0 and not row['dropped'], [row['holding'], row['dropped']])
        checks.check('the banner follows the hand', moved >= MINIMUM_FOLLOW, [round(moved, 1), 'hand', round(hand_moved, 1)])
        at(OPEN_MS + 1000)
        row = state()
        checks.check('the opened hand lets the banner go', row['holding'] == 0 and row['held'] == '', [row['holding'], row['held']])
    finally:
        ingame.stop_tracked_sequence(bench, token)
        bench.post('console', {'command': 'tcl'})
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
