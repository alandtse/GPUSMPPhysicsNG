"""VR hand vibration test with injected controllers: no headset and no person needed.

    python tools/hair-tune/brush_e2e.py [--port 8921] [--parts hair,cape,own,banner] [--cloak NAME] [--cell WhiterunDragonsreach]

Needs a running VR game with the devbench server answering, a save loaded and you holding the VR lock; the banner part also
needs Banner Physics and an hdtSMP64 that lists its strands. It brings the right hand to a test character's hair, to its cape
between two strands, simulated by this plugin and by hdtSMP64, and to a banner between its bones, and checks for each:

  open hand on it       -> the status names what it touches
  hand strokes it       -> it is felt: hair faintest and in the closest ticks, cloth firmer, a banner firmest
  hand at rest on it    -> nothing is felt
  hand closes on hair   -> it takes hold as strongly as HIGGS and no longer strokes; hair hdtSMP64 simulates is held as well
  hand closes on a cape -> it holds the cloth between the strands, which goes with the hand, or gives to it when hdtSMP64 keeps it stiff, until it opens
  vibration strength 0  -> nothing is felt
  holding switched off  -> a stroke is still felt, and HIGGS keeps the hand

It also strokes the player's own cape, which is not to be felt. How a vibration feels in a real controller it cannot tell.
Exit code 0 when every check passes, 3 when something could not be brought to the hand.
"""

import argparse
import itertools
import math
import sys
import time

import banner_grab_e2e
import grab_e2e
import ingame

STROKE_REACH = 0.06            # metres a stroke goes to each side of where the hand is
STROKE_SPEED = 0.07            # metres per second; people stroke hair at 3 to 10 cm/s
STEP_MS = 10
HOLD_MS = 120000               # how long the hand stays where a move ended
CLEAR_OF_HAIR = 15.0           # game units from any hair at which a hand that strokes a cape does not touch it
STEP_AWAY = (0.0, 0.0, 150.0)  # game units, up and clear of everyone
ABOVE_EDGE = 10.0              # game units above a banner's lower edge, between two rows of its bones
WIDEST_GAP = 40.0              # game units between two strands of a cape that still have it between them
HOLD_PLACES = 3                # places between the strands of a cape that a hand tries until one has no strand in reach
PLACES_APART = 8.0             # game units between those places
MINIMUM_BRUSHES = 12           # in the 48 centimetres two strokes go
MINIMUM_GRAB_PULSES = 8        # of the 12 that HIGGS's 60 ms are at one every 5 ms
LIFT = 0.17                    # metres a hand lifts the cape it holds
MINIMUM_GIVE = 0.1             # of that way, which a cape simulated by hdtSMP64 goes with the hand: Cloaks of Skyrim's files lock the upper joints of its strands
SETTINGS = dict(Enabled=True, CollisionEnabled=True, BodyContacts=True, ClaimHeadParts=True, ClaimArmor=True, GrabStrands=True, HapticStrength=1.0)


def between(start, end, share):
    return tuple(a + (b - a) * share for a, b in zip(start, end))


class RightHand:
    """The injected right hand; the left one and the headset rest."""

    def __init__(self, bench):
        self.bench, self.position, self.control = bench, grab_e2e.REST_RIGHT, None
        self.stay(500)
        left, right = (bench.query('nodeWorld', actorFormID=ingame.PLAYER, contains=f'NPC {side} Hand [')['nodes'][0]['position'] for side in 'LR')
        self.across = [(r - l) / (grab_e2e.REST_RIGHT[0] - grab_e2e.REST_LEFT[0]) for l, r in zip(left, right)]  # game units along x per metre

    def play(self, path, milliseconds, closed=False):
        """Moves the hand along path, its place in tracking space by the millisecond, and leaves it where that ends."""
        frames = ingame.tracked_frames(milliseconds + STEP_MS, grab_e2e.left_hand, lambda t: (path(t), closed), STEP_MS)
        frames.append({**frames[-1], 'tMs': milliseconds + HOLD_MS})
        self.control = ingame.start_tracked_sequence(self.bench, frames, 'brush-e2e', self.control)
        self.position = path(milliseconds)
        time.sleep(milliseconds / 1000)

    def stay(self, milliseconds, closed=False):
        self.play(lambda t: self.position, milliseconds, closed)

    def stroke(self, count=2, closed=False):
        """Strokes up and down past where the hand is, and ends there."""
        x, y, z = self.position
        period = 4000 * STROKE_REACH / STROKE_SPEED
        self.play(lambda t: (x, y + STROKE_REACH * (4 * abs((t / period - 0.25) % 1 - 0.5) - 1), z), round(count * period / STEP_MS) * STEP_MS, closed)

    def reach(self, target):
        """Moves the hand itself until its middle is at the point target gives; true once it is."""
        def near():
            gap = ingame.gap_to(self.bench, target)
            if math.hypot(*gap) <= ingame.CLOSE:
                return True
            x, y, _ = self.across
            scale = math.hypot(x, y)
            step = [(gap[0] * x + gap[1] * y) / scale ** 2, gap[2] / scale, (gap[0] * y - gap[1] * x) / scale ** 2]
            start, end = self.position, tuple(p + s for p, s in zip(self.position, step))
            self.play(lambda t: between(start, end, t / 800), 800)
            return False
        return bool(ingame.wait_until(near, 10, 0.3))


def step_away(bench):
    """Moves the player until the hand touches nothing, so that what it comes to next is a first touch; returns the knocks felt so far."""
    ingame.move_player(bench, STEP_AWAY)
    ingame.wait_until(lambda: on(felt(bench)[0], 'nothing'), 5)
    time.sleep(0.5)
    return felt(bench)[1]['touches']


def felt(bench):
    """The right hand's row of the status, and what has been felt so far."""
    rows, grip = grab_e2e.hands(bench)
    return rows['right'], ingame.felt(grip)


def during(bench, move):
    """The right hand's row after a move, and how much each count went up."""
    before = felt(bench)[1]
    move()
    row, after = felt(bench)
    return row, {kind: after[kind] - before[kind] for kind in after}


def on(row, material):
    return row['touching'] == material


def check_stroke(bench, checks, hand, material, label):
    """Strokes what the hand was brought to and then rests on it; returns how many ticks it gave and how strong they were, or None when it was not felt."""
    row, _ = felt(bench)
    checks.check(f'the hand is found on {label}', on(row, material), [row['touching'], round(row['touchDistance'], 1)])
    row, gave = during(bench, hand.stroke)
    strength = row['lastVibration']['start']
    stroked = checks.check(f'stroking {label} is felt', gave['brushes'] >= MINIMUM_BRUSHES and gave['pulsesSent'] > 0, [gave, round(strength, 3), round(row['touchDistance'], 1)])
    time.sleep(0.5)
    row, gave_at_rest = during(bench, lambda: time.sleep(2.5))
    checks.check(f'a hand at rest on {label} feels nothing', on(row, material) and not any(gave_at_rest.values()), [row['touching'], gave_at_rest])
    return (gave['brushes'], strength) if stroked else None


def check_cloth_grab(bench, checks, hand, spots, label, external):
    """Closes the hand on a cape between two strands, at the first of the spots with no strand in reach, lifts it and lets go. external: hdtSMP64 simulates the cape."""
    def clear():
        """Whether no strand is in reach, nor half a second later: the cape sways when the hand comes to it."""
        if felt(bench)[0]['strandsInReach']:
            return False
        time.sleep(0.5)
        return not felt(bench)[0]['strandsInReach']

    at = next((index for index, spot in enumerate(spots, 1) if ingame.bring(bench, spot, grab_e2e.ON_PALM, 'R', 2.0) and ingame.wait_until(clear, 3, 0.1)), None)
    ingame.wait_until(lambda: felt(bench)[0]['clothInReach'], 3)
    row, _ = felt(bench)
    if not checks.setup(f'the palm is on {label} with no strand in reach', at is not None, [at, 'of', len(spots), row['strandsInReach'], round(row['nearestDistance'], 1), row['palmTarget']]):
        return
    where = spots[at - 1]
    checks.check(f'{label} is in reach between its strands', row['clothInReach'] and row['higgsDisabled'], [row['clothInReach'], row['higgsDisabled'], round(row['nearestDistance'], 1), row['palmTarget']])
    row, gave = during(bench, lambda: hand.stay(600, closed=True))
    checks.check(f'a hand that closes on {label} holds the cloth between its strands', row['holdingCloth'] and ('hdtSMP64' in row['held']) == external and gave['grabs'] == 1, [row['holding'], row['held'], gave])
    rest, hand_rest = where(), ingame.hand_point(bench, grab_e2e.ON_PALM)
    x, y, z = hand.position
    hand.play(lambda t: (x, y + LIFT * t / 800, z), 800, closed=True)
    hand.stay(1000, closed=True)
    row, _ = felt(bench)
    way, went = ([b - a for a, b in zip(then, now)] for then, now in ((hand_rest, ingame.hand_point(bench, grab_e2e.ON_PALM)), (rest, where())))
    length = math.hypot(*way)
    along = sum(a * b for a, b in zip(way, went)) / max(length, 0.01)
    follows = along >= MINIMUM_GIVE * length if external else along >= 0.5 * length and row['holdDistance'] <= banner_grab_e2e.MAXIMUM_HOLD_DISTANCE
    checks.check(f'{label} {"gives to" if external else "goes with"} the hand that holds it', row['holdingCloth'] and length > 0 and follows,
                 [row['holding'], row['dropped'], round(row['holdDistance'], 1), round(along, 1), 'hand', round(length, 1)])
    row, gave = during(bench, lambda: hand.stay(600))
    checks.check(f'an opened hand lets {label} go', row['holding'] == 0 and gave['releases'] == 1, [row['holding'], gave])


def spot(bench, actor, names):
    """A function that gives the middle of some bones of an actor as they are now."""
    def now():
        where = ingame.places(bench, actor, names)
        return [sum(axis) / len(where) for axis in zip(*where.values())]
    return now


def densest(where):
    """The bone with the most others close to it."""
    return [max(where, key=lambda name: sum(math.dist(where[name], other) < 5.0 for other in where.values()))]


def gaps_between(where, hair=(), roomy=False):
    """Pairs of bones of neighbouring strands at about the same height: clear of the hair first, and of those halfway down, or with the most room between them."""
    pairs = [pair for pair in itertools.combinations(where, 2)
             if abs(where[pair[0]][2] - where[pair[1]][2]) < 4.0 and 12.0 < math.dist(where[pair[0]], where[pair[1]]) < WIDEST_GAP]
    height = sum(place[2] for place in where.values()) / len(where)

    def rank(pair):
        middle = between(where[pair[0]], where[pair[1]], 0.5)
        clear_of_hair = min([math.dist(middle, other) for other in hair] + [CLEAR_OF_HAIR])
        return -clear_of_hair, -min(math.dist(middle, place) for place in where.values()) if roomy else abs(where[pair[0]][2] - height)
    return sorted(pairs, key=rank)


def hold_places(where, hair=()):
    """The pairs of bones to close a hand between, roomiest first: a strand that sways into reach is taken before the cloth."""
    chosen = {}
    for pair in gaps_between(where, hair, roomy=True):
        middle = between(where[pair[0]], where[pair[1]], 0.5)
        if all(math.dist(middle, other) >= PLACES_APART for other in chosen.values()):
            chosen[pair] = middle
    return list(chosen)[:HOLD_PLACES]


def hair_part(bench, checks, hand, actor, results):
    hair = ingame.hair_of(bench, actor)[1]
    before = felt(bench)[1]
    if not checks.setup('hair is brought to the hand', bool(hair) and ingame.bring(bench, spot(bench, actor, densest(hair))), len(hair)):
        return
    results['hair'] = check_stroke(bench, checks, hand, 'hair', 'hair')
    checks.check('hair gives no knock when the hand comes to it', felt(bench)[1]['touches'] == before['touches'])

    ingame.wait_until(lambda: felt(bench)[0]['palmTarget'] == 'hair', 5)
    row, gave = during(bench, lambda: hand.stay(400, closed=True))
    grab = felt_setting(bench, 'GrabBaseHapticStrength')
    checks.check('a hand that closes on hair feels it as HIGGS has a grab feel', row['holding'] > 0 and gave['grabs'] == 1 and grab is not None and abs(row['lastVibration']['start'] - grab) < 0.01,
                 [row['holding'], gave['grabs'], row['lastVibration'], grab])
    checks.check('one grab is a run of pulses', gave['pulsesSent'] >= MINIMUM_GRAB_PULSES, gave['pulsesSent'])
    row, gave = during(bench, lambda: hand.stroke(1, closed=True))
    checks.check('a closed hand does not stroke', row['holding'] > 0 and gave['brushes'] == 0, [row['holding'], gave])
    row, gave = during(bench, lambda: hand.stay(600))
    checks.check('letting go is felt once', gave['releases'] == 1 and gave['grabs'] == 0, gave)

    bench.set_settings(HapticStrength=0.0)
    _, gave = during(bench, lambda: hand.stroke(1))
    bench.set_settings(HapticStrength=1.0)
    ingame.wait_until(lambda: on(felt(bench)[0], 'hair'), 3, 0.1)  # at strength 0 the status names nothing
    checks.check('at strength 0 nothing is felt', not any(gave.values()) and on(felt(bench)[0], 'hair'), [gave, felt(bench)[0]['touching']])

    bench.set_settings(ClaimHeadParts=False, ClaimArmor=False)
    time.sleep(4)
    reached = not ingame.claims_of(bench, actor) and ingame.bring(bench, spot(bench, actor, densest(hair)))
    if checks.setup('hair hdtSMP64 simulates is brought to the hand', reached and bool(ingame.wait_until(lambda: felt(bench)[0]['palmTarget'] == 'hair', 5)), felt(bench)[0]['palmTarget']):
        checks.check('hair hdtSMP64 simulates feels like hair', bool(ingame.wait_until(lambda: on(felt(bench)[0], 'hair'), 5)), felt(bench)[0]['touching'])
        row, gave = during(bench, lambda: hand.stay(400, closed=True))
        checks.check('a hand that closes on hair hdtSMP64 simulates holds it and feels that', 'hdtSMP64' in row['held'] and gave['grabs'] == 1 and gave['pulsesSent'] >= MINIMUM_GRAB_PULSES, [row['holding'], row['held'], gave])
        hand.stay(600)
    bench.set_settings(ClaimHeadParts=True, ClaimArmor=True)
    ingame.wait_until(lambda: ingame.claims_of(bench, actor), 15)


def felt_setting(bench, name):
    return bench.status()['grip']['haptics']['higgsSettings'].get(name)


def cape_of(bench, actor, before):
    """The simulated bones of the cape an actor was given, once it has it. A wig is claimed anew along with it, but from a physics file it had before."""
    files = {claim['file'] for claim in before.values()}
    fresh = ingame.wait_until(lambda: [ingame.bone_names(claim) for claim in ingame.claims_of(bench, actor).values() if claim['file'] not in files and gaps_between(ingame.places(bench, actor, ingame.bone_names(claim)))], 15)
    return fresh[0] if fresh else None


def moves_own(bench, names):
    """Whether this plugin simulates a cape of the player with these bones; hdtSMP64's own settings can keep it from doing so in first person."""
    tokens = {token for token, claim in ingame.claims_of(bench, ingame.PLAYER).items() if ingame.bone_names(claim) == names}
    return any(not claim['inactive'] for claim in bench.status()['claims'] if claim['token'] in tokens)


def cape_part(bench, checks, hand, actor, results, cloak):
    before = ingame.claims_of(bench, actor)
    bench.command('setTestCrowdCloak', **cloak)
    names = cape_of(bench, actor, before)
    if not checks.setup('the test character wears a cape with strands', bool(names), cloak):
        return
    time.sleep(2)
    hair = [place for claim in ingame.claims_of(bench, actor).values() if ingame.bone_names(claim) != names for place in ingame.places(bench, actor, ingame.bone_names(claim)).values()]
    gap = next(iter(gaps_between(ingame.places(bench, actor, names), hair)), None)

    def hold_spots():
        return [spot(bench, actor, pair) for pair in hold_places(ingame.places(bench, actor, names), hair)]
    knocks = step_away(bench)
    if not checks.setup('the cape is brought to the hand, between two strands', bool(gap) and ingame.bring(bench, spot(bench, actor, gap)), gap):
        return
    results['cape'] = check_stroke(bench, checks, hand, 'cloth', 'a cape')
    checks.check('coming to a cape gives a knock', felt(bench)[1]['touches'] > knocks)

    bench.set_settings(GrabStrands=False)
    row, gave = during(bench, lambda: hand.stroke(1))
    checks.check('with holding switched off a cape is still felt and HIGGS keeps the hand', gave['brushes'] >= MINIMUM_BRUSHES // 2 and not row['higgsDisabled'], [gave['brushes'], row['higgsDisabled']])
    bench.set_settings(GrabStrands=True)
    check_cloth_grab(bench, checks, hand, hold_spots(), 'a cape', False)

    bench.set_settings(ClaimArmor=False)
    time.sleep(4)
    if checks.setup('hdtSMP64 simulates the cape', not any(ingame.bone_names(claim) == names for claim in ingame.claims_of(bench, actor).values()) and ingame.bring(bench, spot(bench, actor, gap))):
        check_stroke(bench, checks, hand, 'cloth', 'a cape hdtSMP64 simulates')
        check_cloth_grab(bench, checks, hand, hold_spots(), 'a cape hdtSMP64 simulates', True)
    bench.set_settings(ClaimArmor=True)


def own_part(bench, checks, hand, cloak):
    before = ingame.claims_of(bench, ingame.PLAYER)
    bench.command('setTestCrowdCloak', **cloak)
    bench.command('setTestCrowdIncludePlayer', enabled=True)
    names = cape_of(bench, ingame.PLAYER, before)
    if not checks.setup('the player wears a cape', bool(names)):
        return
    for simulated in ('this plugin', 'hdtSMP64'):
        bench.set_settings(ClaimArmor=simulated == 'this plugin')
        time.sleep(4)
        if simulated == 'this plugin' and not moves_own(bench, names):
            print("SKIP  the own cape this plugin simulates: hdtSMP64's disable1stPersonViewPhysics keeps it still", flush=True)
            continue
        where = ingame.places(bench, ingame.PLAYER, names)
        nearest = min(where, key=lambda name: math.dist(where[name], ingame.hand_point(bench, ingame.HAND_MIDDLE)))
        reached = hand.reach(spot(bench, ingame.PLAYER, [nearest]))
        row, gave = during(bench, lambda: hand.stroke(1))
        listed = simulated == 'this plugin' or row['strandsInReach'] > 0
        if checks.setup(f'the hand reaches the own cape {simulated} simulates', reached and listed, [nearest, reached, row['strandsInReach'], round(row['nearestDistance'], 1)]):
            checks.check(f'the own cape {simulated} simulates is not felt', on(row, 'nothing') and gave['brushes'] == 0 and gave['touches'] == 0, [row['touching'], gave])
    bench.set_settings(ClaimArmor=True)
    bench.command('setTestCrowdIncludePlayer', enabled=False)


def banner_part(bench, checks, hand, results):
    knocks = step_away(bench)
    hanging = banner_grab_e2e.banners(bench)
    start = ingame.hand_point(bench, ingame.HAND_MIDDLE)
    name = min(hanging, key=lambda ref: math.dist(hanging[ref], start), default=None)

    def target():
        x, y, z = banner_grab_e2e.banners(bench)[name]
        return x, y, z + ABOVE_EDGE
    if not checks.setup('a banner is brought to the hand', name is not None and ingame.bring(bench, target), name):
        return
    results['banner'] = check_stroke(bench, checks, hand, 'banner', 'a banner')
    checks.check('coming to a banner gives a knock', felt(bench)[1]['touches'] > knocks)


def compare(checks, results):
    """Checks that the materials feel different, for those that were stroked."""
    order = [name for name in ('hair', 'cape', 'banner') if results.get(name)]
    strengths = [results[name][1] for name in order]
    if len(order) > 1:
        checks.check(' < '.join(order) + ' in strength', all(a < b for a, b in zip(strengths, strengths[1:])), [round(strength, 3) for strength in strengths])
    if results.get('hair') and results.get('cape'):
        checks.check('hair ticks closer together than cloth', results['hair'][0] >= 1.15 * results['cape'][0], [results['hair'][0], results['cape'][0]])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8921)
    parser.add_argument('--parts', default='hair,cape,own,banner')
    parser.add_argument('--cloak', default='', help='part of the name of the cape to wear, as testCrowdCloaks lists it; the first one by default')
    parser.add_argument('--cell', default='WhiterunDragonsreach', help='a cell with banners')
    args = parser.parse_args()
    parts = args.parts.split(',')
    cloak = {'name': args.cloak} if args.cloak else {'index': 0}
    bench = ingame.Bench(args.port)
    checks = ingame.Checks()
    if not ingame.runs_fast_enough(bench, checks):
        return checks.finish()
    results = {}
    original = bench.query('settings')
    hand = None
    bench.set_settings(**SETTINGS)
    bench.post('console', {'command': 'tcl'})
    try:
        settings = bench.status()['grip']['haptics']['higgsSettings']
        checks.check('HIGGS gives its vibration settings', all(value is not None for value in settings.values()), settings)
        if {'hair', 'cape', 'own'} & set(parts):
            bench.command('spawnTestCrowd', count=1)
            outfit = ingame.wait_until(lambda: bench.query('testCrowdOutfit'), 20)
            actor = outfit[0]['actorFormID'] if outfit else 0
            if checks.setup('a test character has hair', bool(ingame.wait_until(lambda: ingame.claims_of(bench, actor), 40)), hex(actor)):
                time.sleep(4)
                hand = RightHand(bench)
                if 'hair' in parts:
                    hair_part(bench, checks, hand, actor, results)
                if 'cape' in parts:
                    cape_part(bench, checks, hand, actor, results, cloak)
                if 'own' in parts:
                    own_part(bench, checks, hand, cloak)
            bench.command('setTestCrowdCloak', index=-1)
            bench.command('clearTestCrowd')
        if 'banner' in parts:
            if hand:
                ingame.stop_tracked_sequence(bench, hand.control)
                hand = None
            bench.post('console', {'command': f'coc {args.cell}'})
            time.sleep(2)  # until the load begins, the banners of the place left behind are listed
            if checks.setup('banners are loaded', bool(ingame.wait_until(lambda: banner_grab_e2e.banners(bench), 40, 1.0)), args.cell):
                time.sleep(3)
                hand = RightHand(bench)
                banner_part(bench, checks, hand, results)
        compare(checks, results)
    finally:
        if hand:
            ingame.stop_tracked_sequence(bench, hand.control)
        bench.set_settings(**{name: original[name] for name in SETTINGS})
        bench.command('setTestCrowdIncludePlayer', enabled=False)
        bench.command('setTestCrowdCloak', index=-1)
        bench.command('clearTestCrowd')
        bench.post('console', {'command': 'tcl'})
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
