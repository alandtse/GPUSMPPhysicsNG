"""Behead a test crowd in an exterior cell and measure whether hair stays on the severed heads.

The scenario that showed hair stretching and pointing into the air on 2026-11-29: SE, save claude_jiggle, coc
WhiterunOrigin, spawn a crowd of the default character, wait a few seconds, behead them all. Run it on a running game
(GSP_PORT, default 8920) with that save loaded, its lock held and GPUSMP_STANDALONE=1.

    python tools/hair-tune/decap_crowd.py [--count 24] [--settle 6] [--cell WhiterunOrigin] [--shots DIR]

For every claim on a crowd character it counts the simulated bones the solver holds past their reach, and samples three
bones to report how far each scene node of that name is from the nearest head node of its actor, before the beheading
and at several times after. A claim with a bone past its reach, or a node further than --limit units from every head,
is counted as stretched. Essential and protected characters are left out of the crowd unless --unkillable is given,
since they are beheaded but stay alive, which the game itself never does; the end of the run says who died.
Screenshots are taken at each sample.
"""

import argparse
import json
import math
import os
import shutil
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ingame  # noqa: E402

PLAYER = '0x14'
LOAD_SECONDS = 90
COMPILE_SECONDS = 150
SAMPLE_TIMES = (3, 8, 15, 25)


def state(bench):
    return bench.post('inspect', {'kind': 'state'}, 15)


def remove_helmet(bench):
    """The player's helmet blocks first-person captures."""
    items = bench.post('inspect', {'kind': 'inventory', 'formType': 'Armor'}, 15).get('items', [])
    for item in items:
        if item.get('equipped') and any(word in str(item.get('name', '')).lower() for word in ('helm', 'hood', 'mask', 'circlet')):
            bench.post('papyrus', {'action': 'call', 'script': 'Actor', 'function': 'UnequipItem', 'self': {'form': PLAYER},
                                   'args': [{'form': item.get('formId')}, False, True]}, 15)
            return item.get('name')
    return None


def distance(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def crowd_actors(bench):
    return [row['actorFormID'] for row in bench.query('testCrowdOutfit')]


def measure(bench, limit):
    """Per claim on a crowd character: bones past their reach, and the furthest a sampled hair node is from the nearest head node."""
    rows = []
    crowd = set(crowd_actors(bench))
    for claim in bench.query('solverBones').get('claims', []):
        actor = claim['actorFormID']
        if actor not in crowd:
            continue
        heads = [node['position'] for node in bench.query('nodeWorld', actorFormID=actor, contains='NPC Head [Head]').get('nodes', [])]
        bones = claim.get('bones', [])
        picks = [bones[index] for index in sorted({0, len(bones) // 2, len(bones) - 1})] if bones else []
        worst, up = 0.0, 0.0
        for bone in picks:
            for node in bench.query('nodeWorld', actorFormID=actor, contains=bone['name']).get('nodes', []):
                if not heads:
                    continue
                nearest = min(heads, key=lambda head: distance(head, node['position']))
                reach = distance(nearest, node['position'])
                if reach > worst:
                    worst, up = reach, node['position'][2] - nearest[2]
        past = sum(1 for bone in bones if bone.get('exceedsReach'))
        rows.append({'actor': hex(actor), 'file': os.path.basename(str(claim.get('file', ''))), 'heads': len(heads), 'gpu': claim.get('gpuRegistered'),
                     'exceedsReach': past, 'far': round(worst, 1), 'up': round(up, 1), 'stretched': past > 0 or worst > limit})
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--count', type=int, default=24)
    parser.add_argument('--settle', type=float, default=6.0, help='seconds between the spawn and the beheading')
    parser.add_argument('--cell', default='WhiterunOrigin', help='cell to coc to first; empty stays where the save stands')
    parser.add_argument('--limit', type=float, default=120.0, help='units from the nearest head beyond which a hair node counts as stretched')
    parser.add_argument('--shots', help='folder to copy the screenshots to')
    parser.add_argument('--unkillable', action='store_true', help='also spawn essential and protected characters, who survive the beheading')
    parser.add_argument('--no-compile-wait', action='store_true', help='do not wait for Open Shaders to finish compiling')
    arguments = parser.parse_args()
    bench = ingame.Bench(int(os.environ.get('GSP_PORT', '8920')), standalone=True)
    if not state(bench).get('playerLoaded'):
        raise SystemExit('no save is loaded')

    def shot(tag):
        try:
            reply = bench.post('capture', {'action': 'screenshot', 'name': f'decap_{tag}'}, 60)
        except Exception as error:
            print('shot', tag, 'failed:', str(error)[:120], flush=True)
            return
        path = next((value for value in reply.values() if isinstance(value, str) and value.lower().endswith(('.png', '.jpg'))), None)
        if path and arguments.shots and os.path.isfile(path):
            os.makedirs(arguments.shots, exist_ok=True)
            path = shutil.copy(path, arguments.shots)
        print('shot', tag, path or json.dumps(reply)[:200], flush=True)

    last_stretched = set()

    def sample(tag):
        boxes = ingame.dismiss_boxes(bench)
        rows = measure(bench, arguments.limit)
        stretched = [row for row in rows if row['stretched']]
        print(json.dumps({'sample': tag, 'claims': len(rows), 'stretched': len(stretched), 'maxFar': max((row['far'] for row in rows), default=0.0),
                          'exceedsReach': sum(row['exceedsReach'] for row in rows), 'boxes': boxes, 'stretchedClaims': stretched[:8]}), flush=True)
        shot(tag)
        last_stretched.clear()
        last_stretched.update(row['actor'] for row in stretched)
        return len(stretched)

    if arguments.cell:
        bench.post('console', {'command': f'coc {arguments.cell}'}, 15)
        time.sleep(8)
        if not ingame.wait_until(lambda: state(bench).get('playerLoaded'), LOAD_SECONDS, 2):
            raise SystemExit(f'coc {arguments.cell} did not finish in {LOAD_SECONDS} s; blocked by {state(bench).get("blockedBy")}')
        time.sleep(6)
    print('boxes', ingame.dismiss_boxes(bench), flush=True)
    if not arguments.no_compile_wait:
        done = ingame.wait_until(lambda: not bench.post('inspect', {'kind': 'shadercache'}, 15).get('compiling'), COMPILE_SECONDS, 5)
        print('shader compile', 'finished' if done else f'still running after {COMPILE_SECONDS} s', flush=True)
    print('helmet removed:', remove_helmet(bench), flush=True)
    bench.set_settings(Enabled=True)
    bench.command('spawnTestCrowd', count=arguments.count, excludeUnkillable=not arguments.unkillable)
    time.sleep(arguments.settle)
    sample('before')
    bench.command('decapitateTestCrowd', index=-1)
    began, failures = time.time(), 0
    for seconds in SAMPLE_TIMES:
        time.sleep(max(0.0, began + seconds - time.time()))
        failures += sample(f'after{seconds}s')
    print('crowd', json.dumps(bench.query('testCrowdReport'))[:300], flush=True)
    lives = bench.query('testCrowdLives')
    print('lives', json.dumps({'dead': sum(1 for life in lives if life['dead']), 'unkillable': sum(1 for life in lives if life['unkillable']),
                               'bleedingOut': sum(1 for life in lives if life['bleedingOut']), 'of': len(lives)}), flush=True)
    for life in lives:
        if not life['dead'] or hex(life['actorFormID']) in last_stretched:
            print('actor', hex(life['actorFormID']), life['name'], 'dead' if life['dead'] else 'ALIVE', 'unkillable' if life['unkillable'] else '',
                  'STRETCHED' if hex(life['actorFormID']) in last_stretched else '', flush=True)
    print('RESULT', 'STRETCHED' if failures else 'ok', flush=True)
    sys.exit(1 if failures else 0)


if __name__ == '__main__':
    main()
