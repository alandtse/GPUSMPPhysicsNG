"""Restore test: everything the developer tools change is put back, by hand and by a save.

    python tools/hair-tune/restore_e2e.py [--port 8920] [--skip-save] [--npc 0xD0FF4]

Needs a running game with the devbench server answering, a save loaded where at least one adult NPC is loaded, and you
holding the game's lock. It saves once under its own name, SAVE_NAME, never over another save, and loads that save again;
delete it when done. It dresses the player and one NPC, changes the NPC's hair and hair colour, spawns test characters and
beheads one, then compares every item count, worn copy, head part, hair colour and death count with the start:

  restoreEverything -> as at the start, no test character left; a second call changes nothing
  saving mid-test   -> as at the start at once, and again after loading that save, with no test character in it
Exit code 0 when every check passes, 1 when one fails, 3 when the scene could not be set.
"""

import argparse
import json
import sys
import time

import ingame

PLAYER = 0x14
SAVE_NAME = 'gpusmp_restore_test'
SAVE_SECONDS = 60
LOAD_SECONDS = 180


def state(bench, form):
    return bench.query('actorState', actorFormID=form)


def differences(before, after):
    return {key: (before[key], after.get(key)) for key in before if before[key] != after.get(key)}


def loaded_npcs(bench):
    rows = bench.post('inspect', {'kind': 'refs', 'formType': 'Actor', 'limit': 100}).get('refs', [])
    forms = [int(str(row['formId']), 16) for row in rows]
    return [form for form in forms if form != PLAYER and form < ingame.SPAWNED_FORM_FIRST]


def pick_npc(bench, hair):
    """A loaded NPC that wears something, so putting gear back can be seen, and that one of the hairstyles fits."""
    # A base the game made from a levelled list gets a new form ID on every load, so one from a plugin is tried first.
    for form in sorted(loaded_npcs(bench), key=lambda form: state(bench, form).get('base', 0) >= ingame.SPAWNED_FORM_FIRST):
        now = state(bench, form)
        if not (now.get('worn') and now.get('hairColor') and len(now.get('headParts', [])) > 2):
            continue
        for style in hair.values():
            bench.command('dressActor', actorFormID=form, hair=style)
            time.sleep(1)
            fits = state(bench, form)['headParts'] != now['headParts']
            bench.command('restoreEverything')
            time.sleep(1)
            if fits:
                return form
    return None


def change_everything(bench, npc, gear, hair):
    """Dresses the player and the NPC in what they do not own, changes the NPC's looks and kills a test character."""
    bench.command('spawnTestCrowd', count=4, excludeUnkillable=True)
    ingame.wait_until(lambda: bench.query('testCrowdReport')['count'] == 4, 20)
    time.sleep(4)
    bench.command('setTestCrowdIncludePlayer', enabled=True)
    bench.command('cycleTestCrowdArmor', step=1)
    time.sleep(1)
    bench.command('cycleTestCrowdArmor', step=1)
    bench.command('setTestCrowdCloak', index=0)
    bench.command('setTestCrowdWig', index=0)
    bench.command('setTestCrowdHairColor', color='Black')
    bench.command('dressActor', actorFormID=npc, gear=gear, hair=hair, hairColor='Skyrim.esm|0x0A042F')
    time.sleep(2)
    bench.command('decapitateTestCrowd', index=0)
    time.sleep(2)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--port', type=int, default=8920)
    parser.add_argument('--skip-save', action='store_true')
    parser.add_argument('--npc', type=lambda text: int(text, 0), help='form ID of the NPC to use instead of picking one')
    arguments = parser.parse_args()
    bench = ingame.Bench(arguments.port)
    checks = ingame.Checks()

    bench.command('restoreEverything')
    time.sleep(2)
    armors = bench.query('testCrowdArmors', limit=40)['armors']
    cloaks = bench.query('testCrowdCloaks', limit=5)['cloaks']
    gear = [row['formId'] for row in armors[20:21] + cloaks[:1]]
    hair = {}
    for row in bench.query('testCrowdHairParts', filter='maleNord', limit=400)['parts']:
        hair.setdefault('female' if 'female' in row['name'].lower() else 'male', row['formId'])
    npc = arguments.npc or pick_npc(bench, hair)
    if not checks.setup('a dressed adult NPC is loaded', npc is not None):
        return checks.finish()
    start = {form: state(bench, form) for form in (PLAYER, npc)}
    print('player', start[PLAYER]['name'], 'NPC', start[npc]['name'], 'gear', gear, 'hair', hair, flush=True)

    def dirty(label):
        """Changes everything and checks that it took, so an empty restore cannot pass."""
        for style in hair.values():
            change_everything(bench, npc, gear, style)
            now = differences(start[npc], state(bench, npc))
            if 'headParts' in now:
                break
        checks.setup(f'{label}: the player was changed', {'counts', 'worn'} <= set(differences(start[PLAYER], state(bench, PLAYER))))
        checks.setup(f'{label}: the NPC was changed', {'counts', 'worn', 'headParts', 'hairColor'} <= set(now), str(sorted(now)))

    def compare(label):
        for name, form in (('player', PLAYER), ('NPC', npc)):
            changed = differences(start[form], state(bench, form))
            checks.check(f'{label}: the {name} is as at the start', not changed, json.dumps(changed)[:600])

    dirty('by hand')
    crowd = {row['actorFormID'] for row in bench.query('testCrowdOutfit')} - {PLAYER}
    checks.check('every test character has a form ID of its own', len(crowd) == 4, str([hex(form) for form in crowd]))
    bench.command('restoreEverything')
    time.sleep(3)
    print(bench.query('restoreStatus'), flush=True)
    compare('restoreEverything')
    checks.check('restoreEverything: nothing is left changed', bench.query('restoreStatus')['active'] == 0)
    checks.check('restoreEverything: no test character stands', bench.query('testCrowdReport')['count'] == 0)
    bench.command('restoreEverything')
    time.sleep(2)
    compare('a second restoreEverything')

    if not arguments.skip_save:
        dirty('before a save')
        crowd |= {row['actorFormID'] for row in bench.query('testCrowdOutfit')} - {PLAYER}
        bench.post('game', {'action': 'save', 'name': SAVE_NAME})
        saved = ingame.wait_until(lambda: any(row['name'] == SAVE_NAME for row in bench.post('game', {'action': 'list', 'filter': SAVE_NAME})['saves']), SAVE_SECONDS)
        checks.setup('the save was written', saved)
        time.sleep(3)
        print(bench.query('restoreStatus'), flush=True)
        compare('right after saving')
        checks.check('the test characters still stand after a save', bench.query('testCrowdReport')['count'] == 4)
        # What is changed after the save must not leak into the loaded game either.
        bench.command('setTestCrowdHairColor', color='Black')
        bench.command('dressActor', actorFormID=npc, gear=gear, hairColor='Skyrim.esm|0x0A042F')
        time.sleep(2)
        bench.post('game', {'action': 'load', 'name': SAVE_NAME})
        time.sleep(5)
        loaded = ingame.wait_until(lambda: bench.post('inspect', {'kind': 'state'}, 5).get('playerLoaded'), LOAD_SECONDS, 2)
        checks.setup('the save loaded', loaded)
        time.sleep(8)
        compare('after loading the save')
        present = [hex(form) for form in crowd if 'error' not in state(bench, form)]
        checks.check('no test character is in the save, cleared ones neither', not present, str(present))
        checks.check('nothing is recorded as changed after a load', bench.query('restoreStatus')['active'] == 0, str(bench.query('restoreStatus')))
    return checks.finish()


if __name__ == '__main__':
    sys.exit(main())
