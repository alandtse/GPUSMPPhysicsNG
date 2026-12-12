"""Activation rules test: a dead actor idles its claims by the SkipDeadActors rule.

    python tools/hair-tune/rules_e2e.py [--port 8920]

Needs a running game with the plugin and GPUSMP_STANDALONE=1, and you holding the game's lock. It spawns a small crowd, kills
one actor, and reads each claim's `inactive` flag under rule Always (1), Never (2) and Match (0). A scene that cannot be
set (no killable actor) is reported as not ready, never as a failure of the plugin. Exit code 0 when every check passes, 1 when one fails, 3 when none fails but the scene was not set.
"""

import argparse
import os
import sys
import time

import ingame

PLAYER = 0x14
CROWD = 6
RULE_MATCH, RULE_ALWAYS, RULE_NEVER = 0, 1, 2


def claims_by_actor(bench):
    """Each actor's claims, by form id, with the kind of claim: a hair part or armor."""
    found = {}
    for claim in bench.status().get('claims', []):
        claim['kind'] = 'hairPart' if claim.get('headPart') else 'armor'
        found.setdefault(claim['actorFormID'], []).append(claim)
    return found


def idle_flags(bench, actor):
    """(per kind, the sorted inactive flags of that kind's claims; the claim count) for one actor."""
    rows = claims_by_actor(bench).get(actor, [])
    return {kind: sorted(bool(c.get('inactive')) for c in rows if c['kind'] == kind) for kind in ('hairPart', 'armor')}, len(rows)


def all_idle(flags, kind):
    return bool(flags[kind]) and all(flags[kind])


def none_idle(flags):
    return not any(any(values) for values in flags.values())


def apply_rule(bench, seconds=8, **rules):
    bench.set_settings(**rules)
    bench.command('reevaluate')
    time.sleep(seconds)


def dead_actor_checks(bench, checks, crowd):
    candidates = [a for a, rows in crowd.items() if a != PLAYER and any(r['kind'] == 'hairPart' for r in rows)]
    if not checks.setup('two crowd actors have a hair claim', len(candidates) >= 2, f'{len(candidates)} of {len(crowd)}'):
        return
    flags, _ = idle_flags(bench, candidates[0])
    checks.check('baseline: nothing idle', none_idle(flags), flags)
    apply_rule(bench, 6, SkipDeadActors=RULE_ALWAYS)
    dead = ingame.kill_one(bench, candidates)
    if not checks.setup('an actor could be killed', dead is not None, f'tried {len(candidates)}'):
        return
    time.sleep(6)
    other = next(a for a in candidates if a != dead)
    flags, _ = idle_flags(bench, dead)
    checks.check('dead actor, rule Always: its hair claims idle', all_idle(flags, 'hairPart'), flags)
    checks.check('dead actor, rule Always: a living actor keeps simulating', none_idle(idle_flags(bench, other)[0]), idle_flags(bench, other)[0])
    apply_rule(bench, SkipDeadActors=RULE_NEVER)
    flags, count = idle_flags(bench, dead)
    checks.check('dead actor, rule Never: its claims simulate again', none_idle(flags) and count > 0, flags)
    apply_rule(bench, SkipDeadActors=RULE_MATCH)
    flags, count = idle_flags(bench, dead)
    checks.check('dead actor, rule Match with hdtSMP64 off: its claims simulate', none_idle(flags) and count > 0, flags)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=int(os.environ.get('GSP_PORT', '8920')))
    args = parser.parse_args()
    bench = ingame.Bench(args.port, standalone=True)
    checks = ingame.Checks()
    try:
        ingame.clear_ui(bench)
        bench.command('clearTestCrowd')
        time.sleep(4)
        bench.set_settings(Enabled=True, SkipDeadActors=RULE_MATCH)
        bench.command('spawnTestCrowd', count=CROWD, bases=(ingame.PERF_CROWD_BASES * 3)[:CROWD])
        placed = ingame.wait_until(lambda: len(claims_by_actor(bench)) > 1, 60, 2)
        time.sleep(10)
        bench.command('reevaluate')
        time.sleep(8)
        crowd = claims_by_actor(bench)
        kinds = {r['kind'] for r in crowd.get(PLAYER, [])}
        checks.setup('the crowd spawned', bool(placed), len(crowd))
        checks.check('the player has a hair claim and an armor claim', {'hairPart', 'armor'} <= kinds, sorted(kinds))
        dead_actor_checks(bench, checks, crowd)
    finally:
        bench.set_settings(SkipDeadActors=RULE_MATCH)
        bench.command('clearTestCrowd')
        ingame.clear_ui(bench)
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
