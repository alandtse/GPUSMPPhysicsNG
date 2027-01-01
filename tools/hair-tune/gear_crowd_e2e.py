"""Gear crowd test: a seeded sample is wide and repeatable, and a saved recipe gives the same crowd in another launch.

    python tools/hair-tune/gear_crowd_e2e.py [--port 8920] [--sweep PIECES] [--expect FILE | --write FILE]

Needs a running game with the devbench server answering, a save loaded and you holding the game's lock. In the first launch
pass --write FILE: it samples a crowd, saves it as the recipe RECIPE and writes the crowd that stands to FILE. In a second
launch from the same save pass --expect FILE: it loads the recipe and compares. --sweep also covers that many pieces.
Exit code 0 when every check passes, 1 when one fails, 3 when the scene could not be set.
"""

import argparse
import collections
import json
import pathlib
import sys
import time

import ingame

RECIPE = 'e2e sample'
COUNT = 12
SEED = 7
RUN_SECONDS = 120


def run(bench, command, seconds=RUN_SECONDS, /, **args):
    bench.command(command, **args)
    time.sleep(1)
    ingame.wait_until(lambda: not bench.query('crowdGearReport')['busy'], seconds, 1)
    report = bench.query('crowdGearReport')
    print(command, report['status'], flush=True)
    for row in report['pieces']:
        if row['result'] != 'claimed':
            print('   ', row['result'], row['kind'], row['form'], row['name'], row.get('detail', ''), flush=True)
    return report


def crowd(bench):
    return bench.query('crowdRecipe')


def results(report):
    return {(row['form'], row['kind'], row['result']) for row in report['pieces']}


def looks(recipe):
    """The crowd without where it stands."""
    return [{key: value for key, value in row.items() if key not in ('offset', 'turn')} for row in recipe['characters']]


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8920)
    parser.add_argument('--sweep', type=int, default=0, help='also sweep this many pieces')
    parser.add_argument('--write', type=pathlib.Path)
    parser.add_argument('--expect', type=pathlib.Path)
    arguments = parser.parse_args()
    bench = ingame.Bench(arguments.port)
    checks = ingame.Checks()

    if arguments.expect:
        wanted = json.loads(arguments.expect.read_text())
        report = run(bench, 'loadCrowdRecipe', name=RECIPE)
        now = crowd(bench)
        checks.check('no piece is missing', not {'missing', 'different'} & set(report['totals']), str(report['totals']))
        checks.check('the same people in the same gear', looks(now) == looks(wanted['crowd']))
        moved = [max(abs(a - b) for a, b in zip(one['offset'], other['offset'])) for one, other in zip(now['characters'], wanted['crowd']['characters'])]
        checks.check('they stand where they stood', max(moved) < 1.0 and now['place'] == wanted['crowd']['place'], f'moved at most {max(moved):.2f}')
        now, before = results(report), {tuple(row) for row in wanted['results']}
        checks.check('each piece had the same result', now == before, str(sorted(now ^ before))[:400])
    first = run(bench, 'spawnGearCrowd', count=COUNT, seed=SEED)
    sample = crowd(bench)
    if not checks.setup('a sample stands', len(sample['characters']) == COUNT, f"{len(sample['characters'])} of {COUNT}"):
        return checks.finish()
    kinds = collections.Counter(row['kind'] for row in first['pieces'])
    plugins = {row['form'].split('|')[0] for row in first['pieces']}
    checks.check('the sample spans kinds and mods', len(kinds) >= 3 and len(plugins) >= 5, f'{dict(kinds)}, {len(plugins)} mods')
    checks.check('most of the sample is claimed', first['totals'].get('claimed', 0) >= len(first['pieces']) / 2, str(first['totals']))
    if arguments.expect:
        checks.check('the seed gives the same sample in another launch', looks(sample) == looks(wanted['crowd']))
    if arguments.write:
        bench.command('saveCrowdRecipe', name=RECIPE)
        time.sleep(1)
        checks.check('the recipe is listed', RECIPE in bench.query('crowdRecipes'), bench.query('crowdGearReport')['status'])
        arguments.write.write_text(json.dumps({'crowd': sample, 'results': sorted(results(first))}, indent=1))
    second = run(bench, 'spawnGearCrowd', count=COUNT, seed=SEED + 1)
    checks.check('another seed gives another sample', looks(crowd(bench)) != looks(sample), str(second['totals']))
    if arguments.sweep:
        report = run(bench, 'sweepGear', 280, limit=arguments.sweep)
        checks.check('the sweep judged every piece it took', sum(report['totals'].values()) >= arguments.sweep, str(report['totals']))
        checks.check('the sweep left no test character', ingame.wait_until(lambda: bench.query('testCrowdReport')['count'] == 0, 10))
    bench.command('restoreEverything')
    time.sleep(2)
    checks.check('nothing is left changed', bench.query('restoreStatus')['active'] == 0, str(bench.query('restoreStatus')))
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
