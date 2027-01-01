"""Test of holding a banner with the Activate key in flat Skyrim, with Banner Physics and hdtSMP64 loaded.

    python tools/hair-tune/banner_view_e2e.py [--port 8920] [--cell WhiterunDragonsreach] [--next WhiterunExterior04]

Needs a running SE or AE game with Banner Physics and an hdtSMP64 that has the grip service, the devbench server answering,
a save loaded, and you holding the SE lock. Activate must be on its default key, E. It goes to a cell with banners, brings
the view to a banner's bone and then to the cloth between four bones, and checks:

  banners            -> are simulated, move, and none jumps
  held key           -> the banner is held, and it goes with the view
  next press         -> lets go, and the banner hangs as before
  cell left with it  -> nothing stays held in the next cell
  torn while held    -> all banners tear, and the next press lets go (needs bDebug=1 under [General] in BannerPhysics.ini)

Exit code 0 when every check passes, 3 when no banner could be brought into the view.
"""

import argparse
import math
import sys
import time

import banner_grab_e2e
import ingame
import view_grab_e2e

AWAY = 80.0
HOLD_SECONDS = 0.8
TURN_DEGREES = 8.0          # 11 units at the distance the banner is seen from
MINIMUM_FOLLOW = 5.0
MAXIMUM_JUMP = 40.0         # game units a banner's lower end may move in two seconds while nobody touches it
MAXIMUM_REST = 15.0         # game units a banner may hang from where it hung before it was held; the draught moves it too


def report(bench, **args):
    return bench.post('inspect', {'kind': 'bannerphysics', **args})


def camera(bench):
    state = bench.post('camera', {'action': 'get'})
    return [state[key] for key in ('camX', 'camY', 'camZ')]


def free_side(bench, name, place):
    """The level direction off the banner's face in which the view has room, or None."""
    left, right = banner_grab_e2e.lowest_cell(bench, name)[:2]
    across = (right[0] - left[0], right[1] - left[1])
    length = math.hypot(*across) or 1.0
    normal = (-across[1] / length, across[0] / length)
    for side in (normal, (-normal[0], -normal[1])):
        near = [place[0] + side[0] * 12.0, place[1] + side[1] * 12.0, place[2]]
        far = [place[0] + side[0] * (AWAY + 25.0), place[1] + side[1] * (AWAY + 25.0), place[2]]
        if not bench.post('inspect', {'kind': 'ray', 'rays': [near + far]})['rays'][0]['hit']:
            return side
    return None


def look_at(bench, place, side):
    """Puts the first-person view AWAY from the place and at it; true once the line of view passes it."""
    def near():
        target = place()
        wanted = [target[0] + side[0] * AWAY, target[1] + side[1] * AWAY, target[2]]
        gap = [w - c for w, c in zip(wanted, camera(bench))]
        if math.hypot(*gap) > 1.5:
            ingame.move_player(bench, gap)
            time.sleep(0.6)
        view_grab_e2e.turn(bench, 'z', math.degrees(math.atan2(-side[0], -side[1])))
        view_grab_e2e.turn(bench, 'x', 0.0)
        time.sleep(0.3)
        return math.dist(camera(bench), [target[0] + side[0] * AWAY, target[1] + side[1] * AWAY, target[2]]) <= 2.5
    return bool(ingame.wait_until(near, 12, 0.2))


def hold(bench, checks, where, place, side):
    """Takes hold of the banner; true while it is held."""
    if not checks.setup(f'a banner is in the view {where}', look_at(bench, place, side)):
        return False
    down = view_grab_e2e.press(bench, HOLD_SECONDS)
    state = view_grab_e2e.view(bench)
    return checks.check(f'the held key takes the banner {where}, and it stays held', state['holding'] > 0 and state['closed'] and 'banner' in state['held'],
                        [down, state['holding'], state['holdingCloth'], state['held'], round(state['holdDistance'], 1)])


def let_go(bench, checks, where):
    view_grab_e2e.press(bench, 0.1)
    state = view_grab_e2e.view(bench)
    checks.check(f'the next press lets go of the banner {where}', state['holding'] == 0 and not state['closed'], [state['holding'], state['closed']])


def check_banners(bench, checks):
    first = banner_grab_e2e.banners(bench)
    speeds, jumps = [], {}
    for _ in range(3):
        time.sleep(2.0)
        state = report(bench)
        now = banner_grab_e2e.banners(bench)
        speeds.append(max((row['maxSpeed'] for row in state['banners']), default=0.0))
        for name in first.keys() & now.keys():
            jumps[name] = max(jumps.get(name, 0.0), math.dist(first[name], now[name]))
        first = now
    checks.check('the banners are simulated', state['connected'] and not state['loading'] and state['systems'] == len(state['banners']) > 0, [state['systems'], len(state['banners'])])
    checks.check('the banners move', max(speeds) > 0.0, [round(speed, 1) for speed in speeds])
    worst = max(jumps, key=jumps.get)
    checks.check('no banner jumps', jumps[worst] <= MAXIMUM_JUMP, [worst, round(jumps[worst], 1)])


def check_hold(bench, checks, where, place, side):
    rest = place()
    if not hold(bench, checks, where, place, side):
        return
    before, yaw = place(), view_grab_e2e.angle(bench, 'Z')
    view_grab_e2e.turn(bench, 'z', yaw + TURN_DEGREES)
    time.sleep(1.5)
    state, moved = view_grab_e2e.view(bench), math.dist(place(), before)
    checks.check(f'the banner goes with the view {where}', moved >= MINIMUM_FOLLOW and state['holding'] > 0, [round(moved, 1), state['holding'], round(state['holdDistance'], 1)])
    let_go(bench, checks, where)
    time.sleep(5.0)
    checks.check(f'the banner hangs as before {where}', math.dist(place(), rest) <= MAXIMUM_REST, round(math.dist(place(), rest), 1))


def check_tear(bench, checks, place, side):
    if not hold(bench, checks, 'to be torn', place, side):
        return
    report(bench, debug='cutRow')
    time.sleep(4.0)
    answer = str(report(bench).get('debug'))
    if not checks.setup('Banner Physics cuts on request', 'broke' in answer and 'broke 0 ' not in answer, answer):
        return
    state = view_grab_e2e.view(bench)
    print('  after the cut', [state['holding'], state['closed'], state['held'], round(state['holdDistance'], 1), state['dropped']], flush=True)
    if state['closed']:
        let_go(bench, checks, 'that was torn')
    report(bench, debug='sepDump')
    time.sleep(1.0)
    print('  ', str(report(bench).get('debug'))[:300], flush=True)
    speeds = [row['maxSpeed'] for row in report(bench)['banners']]
    checks.check('the torn banners keep a sane speed', all(math.isfinite(speed) and speed < 2000.0 for speed in speeds), round(max(speeds), 1))


def go(bench, cell):
    bench.post('console', {'command': f'coc {cell}'})
    time.sleep(2)  # until the load begins, the banners of the place left behind are listed
    return bool(ingame.wait_until(lambda: bool(banner_grab_e2e.banners(bench)), 40, 1.0))


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8920)
    parser.add_argument('--cell', default='WhiterunDragonsreach')
    parser.add_argument('--next', default='WhiterunExterior04')
    args = parser.parse_args()
    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    if not checks.setup('the game is flat Skyrim', not bench.post('inspect', {'kind': 'state'}).get('vr')) or not ingame.runs_fast_enough(bench, checks):
        return checks.finish()
    ingame.clear_ui(bench)
    bench.set_settings(Enabled=True, BodyContacts=True, GrabStrands=True)
    if not checks.setup('banners are loaded', go(bench, args.cell), args.cell):
        return checks.finish()
    time.sleep(4)
    checks.setup("hdtSMP64's grip service is used", bench.status()['grip']['hdtGripService'])
    check_banners(bench, checks)
    bench.post('camera', {'action': 'setPov', 'pov': 'first'})
    bench.post('console', {'command': 'tcl'})
    try:
        eye = camera(bench)
        ordered = sorted(banner_grab_e2e.banners(bench).items(), key=lambda row: math.dist(row[1], eye))
        name, side = next(((name, side) for name, place in ordered[:8] if (side := free_side(bench, name, place))), (None, None))
        if not checks.setup('a banner has room before it', name is not None, name):
            return checks.finish()
        bone = lambda: banner_grab_e2e.banners(bench)[name]
        cloth = lambda: [sum(axis) / 4 for axis in zip(*banner_grab_e2e.lowest_cell(bench, name))]
        check_hold(bench, checks, 'at a bone', bone, side)
        check_hold(bench, checks, 'between its bones', cloth, side)
        if hold(bench, checks, 'as the cell is left', bone, side):
            arrived = go(bench, args.next)
            time.sleep(3)
            state = view_grab_e2e.view(bench)
            checks.check('nothing stays held in the next cell', state['holding'] == 0 and not state['closed'], [state['holding'], state['closed'], state['held']])
            checks.check('the banners of the next cell are simulated', arrived and report(bench)['systems'] > 0, report(bench)['systems'])
            if not checks.setup('the banners are back', go(bench, args.cell) and bool(ingame.wait_until(lambda: name in banner_grab_e2e.banners(bench), 20)), name):
                return checks.finish()
            time.sleep(4)
        check_tear(bench, checks, bone, side)
    finally:
        bench.post('input', {'device': 'keyboard', 'action': 'releaseAll', 'owner': view_grab_e2e.OWNER})
        bench.post('console', {'command': 'tcl'})
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
