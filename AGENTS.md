# AGENTS.md

Guidance for coding agents working in this repository. Claude Code loads it through `.claude/CLAUDE.md`.

GPUSMPPhysicsNG is a standalone SKSE plugin (one DLL for SE, AE and VR) that runs hdtSMP64's skinned-mesh physics on
the GPU. Open Shaders is not a dependency; it is an optional source of wind only.

## Build and test

```powershell
xmake f -a x64 -m releasedbg --toolchain=msvc --tests=y -y
xmake build
xmake run GPUSMPPhysicsNG-Tests
```

Run xmake from PowerShell, not Bash. All Catch2 cases must pass before a commit.

`tools/game/build_shader_cache.ps1` fills a `ShaderCache` folder from the unit tests (the `RigidSetup` compile, 3 s, is the longest); ship it as `Data/SKSE/Plugins/GPUSMPPhysicsNG/ShaderCache`. Entries are keyed by shader path under the shader
root and checked by a content hash of the source and its includes, so a cache built elsewhere stays valid. The skinning and
debug-line shaders are not in it; they compile quickly.

Deploy to a game's `Data` folder: set `GPUSMP_DEPLOY=1` plus `SkyrimVRPluginTargets` or `SkyrimPluginTargets`, then build.
It copies the DLL (skipped while the game runs) and `shaders/` to `Data/SKSE/Plugins/GPUSMPPhysicsNG/Shaders`.
Deploy only while holding that game's lock (below).

## Layout

- `src/` plugin code; `src/Features/SmpPhysics.cpp` is the feature, `src/d3d/GpuSolver.cpp` the solver host,
  `src/GpuPass.h` + `src/GpuPassTimer.h` per-pass GPU timing (`CS_GPU_PASS`).
- `shaders/` HLSL, shipped as loose files next to the DLL.
- `tests/` Catch2. Test the real code, never a pasted copy of it.
- `tools/hair-tune/` in-game suites driven over devbench; `tools/game/` quick checks.
- `docs/PARITY.md`, `docs/PERFORMANCE.md`, `docs/perf-data/` measured evidence; update them when a result changes.

## Code rules

- Comments: none by default; one or two lines only when the WHY is not obvious and a change would break it silently.
- Minimal churn: touch only the lines the change needs; no reformatting or reordering.
- Name every D3D11 resource (`Util::SetResourceName`-style names, `"SmpPhysics::Thing"`, views with ` SRV`/` UAV`).
- Wrap each render pass entry in `CS_GPU_PASS("Feature::Pass")`.
- Features disable cleanly on shader-compile or D3D failure; never crash the game.
- New C++ logic gets a Catch2 test. Python is for the in-game tooling only.
- Commits: Conventional Commits `type(scope): description`, title <= 50 chars, body wrapped at 72. Pick the type for
  release impact (build/test/ci are not `fix:`). End with the attribution lines the session gives.
- The remote is `alandtse/GPUSMPPhysicsNG` on GitHub. Pull requests target `main` and are squash-merged, so the PR title is
  what the release reads. Never push to `main`; ask before pushing a branch or opening a pull request.

## In-game testing

Devbench is the test interface. The plugin owns the `gpusmp.actions` tool (owners `SmpPhysics`, `TestCrowd`); set
`GPUSMP_STANDALONE=1` so `tools/hair-tune/ingame.py` routes there. Ports: SE 8920, VR 8921, but confirm with
`inspect{kind:state}` (the `vr` field tells SE from VR); see `~/.claude/devbench-usage.md`.

Coordination with other agents is mandatory (`~/.claude/skyrim-game-coordination.md`):

- SE and VR are separate games. Take the lock with `~/.claude/tools/skyrim-game.ps1` (acquire, renew, release,
  clear-running) before deploying or launching; never preempt or kill a game another agent holds.
- Gate the deploy on a successful acquire. Do not make your own backup of the DLLs or shaders: a rebuild is the way back. Copy
  only what git cannot recreate, such as `Settings.json` or hdtSMP64's `configs.json`, and delete the copy when the test ends.
- Launch the game yourself with the plugin installed and load the test save; VR needs a headset or the SteamVR null driver.
- Quit with the `qqq` console command, never taskkill. Release the lock and turn the null driver off afterwards.
- Perf runs mark the machine do-not-disturb; keep every run under 5 minutes.
- SE can show a warning modal that blocks devbench captures until it is dismissed. Dismiss it and carry on; do not switch to VR
  to avoid it. When SE captures look wrong, check for a modal first.

The test installs keep `"ClothMode": 2` in `Settings.json`, so every cloak runs as vertex cloth. A cloak worn when the save
loads is not classified until the player takes it off and puts it on in third person.

Suites (all need a game running with the plugin and `GPUSMP_STANDALONE=1`):

| Script                                            | Covers                                                                             |
| ------------------------------------------------- | ---------------------------------------------------------------------------------- |
| `tools/hair-tune/grab_e2e.py`                     | hand grab, HIGGS gate, hold, pull, drop, haptics                                   |
| `tools/hair-tune/brush_e2e.py`                    | what a hand feels as it strokes, rests on and closes on hair, a cape and a banner  |
| `tools/hair-tune/banner_grab_e2e.py`              | a banner is held at a bone and between bones, follows the hand and is let go       |
| `tools/hair-tune/view_grab_e2e.py`                | flat Skyrim: hair held with the Activate key, short presses left to the game       |
| `tools/hair-tune/banner_view_e2e.py`              | holding a banner with Activate in flat Skyrim, cell change, tearing                |
| `tools/hair-tune/contact_e2e.py`                  | probe and hand capsules as colliders                                               |
| `tools/hair-tune/cloth_hold_e2e.py`               | a cape drawn from cloth goes with the hand that holds it and falls back            |
| `tools/hair-tune/pose_e2e.py`                     | outfits, idles, overlay, pull                                                      |
| `tools/hair-tune/rules_e2e.py`                    | a dead actor idles its claims by rule                                              |
| `tools/hair-tune/smp_parity_e2e.py`               | comparison against hdtSMP64 (needs its baseline)                                   |
| `tools/hair-tune/armor_collision_e2e.py`          | a worn armor's claim: steady at rest, probes push it, collision off declines it    |
| `tools/hair-tune/cloth_range_e2e.py`              | a cape past the simulation distance, back in range, and with a sword put on        |
| `tools/hair-tune/decap_crowd.py`                  | beheads a killable test crowd and counts hair bones held past their reach          |
| `tools/hair-tune/limit_probe.py`                  | measures joint angles against their limits through a hold and release on real hair |
| `tools/hair-tune/wind_probe.py`                   | measures how far the wind moves real hair, in the head frame, per wind strength    |
| `tools/hair-tune/world_e2e.py`                    | world geometry: the pool follows the setting and objects, hair touches a wall      |
| `tools/game/check_actions.py`, `check_overlay.py` | quick devbench and overlay sanity (`GSP_PORT`)                                     |
| `tools/hair-tune/restore_e2e.py`                  | what the tools change on the player and an NPC is put back, by hand and by a save  |
| `tools/hair-tune/gear_crowd_e2e.py`               | a seeded gear sample, a saved recipe in a second launch, and a gear sweep          |
| `tools/game/havok_step_probe.py`                  | times the engine's Havok world step in three scenes, the last with ragdolls        |

A suite exits 0 when every check passes, 1 when one fails and 3 when none fails but it could not set its scene (no killable actor, a hand suite in a game that runs below 20 fps or stands still): a 3 says nothing about the plugin.

Known failures and their causes are in `docs/PARITY.md`. Run the `restoreEverything` command (owner `TestCrowd`) and toggle
`Enabled` between suites.

### What the test tools change, and crowds that repeat

Anything a tool does to a character or NPC base goes through `TestBench::Restorer`, which records the state from before the
first change. A new tool must call it too, or its changes stay in the player's save. `restoreEverything` puts all of it back,
and so does saving the game; test characters are left out of the save. A character that is not loaded is finished when it loads
next, in this session or a later one (the co-save keeps the list).

`spawnGearCrowd` dresses a crowd in a wide sample of the installed physics gear from a seed. `saveCrowdRecipe` and
`loadCrowdRecipe` keep a crowd as `Data/SKSE/Plugins/GPUSMPPhysicsNG/Crowds/<name>.json`, with forms as plugin and local ID, and
report what is missing. `sweepGear` tries every piece once. Weather, wind and the phase of an idle are not part of a recipe.

## Performance comparisons

`docs/perf-data/smp_ab.py` runs hdtSMP64, a reference build and this plugin on one scene. Lift every throttle so no arm
simulates fewer actors: hdtSMP64 `configs.json` and `userConfigs.json`, which overrides it (`autoAdjustMaxSkeletons` false, `maximumActiveSkeletons` 1000,
`budgetMs` 1000, `minCullingDistance` 100000, `minScreenSizePercent` 0, restore both afterwards) and here
`MaxClaims`/`MaxSimulatedClaims` 256 and `SimulationDistance` 20000. The VR null driver caps the
frame near 31 ms and hides frame time, so use SE for frame time and VR for per-pass GPU cost (`gpuPassTiming` command,
`gpuPassStats` query). State the result against the frame budget (VR 11.1 ms, flat 16.7 ms).
The crowd test's steps, numbers and validity checks are in `docs/perf-data/CROWD_TEST.md`.

### A line in the perf log with every solver commit

`tools/game/perf_check.py` measures this build against hdtSMP64 in the settings the game has (no throttle lifted) and
appends a line to `docs/perf-data/perf_log.jsonl`: the commit, frame time for both standing and running, the work the
contact passes do, and the GPU cost of each pass per solver step. Run it under a perf-test lock before committing a change
to the solver, its shaders or its settings, and put the before and after in the commit body. The log is how a regression
is traced to its commit: without a line per commit it has to be bisected by hand.

A change that adds work per claim (a contact pass, a surface, a credit) also needs the crowd: run
`docs/perf-data/smp_ab.py <port> 10,30` on it and on the build before it, each under a perf-test lock, and put the frame
times of both crowd sizes, ours and hdtSMP64's, in the commit body. Its crowd dances, so every claim moves while it is timed.

- The frame time has more than one steady state: a longer frame takes more solver steps, each of which costs GPU time. Read
  it with the steps per frame and compare the cost per step, not two frame times from different launches.
- The per-pass GPU timers shift a pass's cost onto the pass that reads its output. Trust their total and the frame time;
  to find what a pass costs, skip it and measure the frame.
- A list that every thread of a pass reads each step must live in GPU memory (`UploadDynamic(..., true)`), not in a
  CPU-writable buffer: that alone took this solver from 47 ms a frame to 9.5.

### Profiling a crowd with Tracy

When the dancing crowd shows the plugin no faster than hdtSMP64, or a change adds work per claim, find where the time goes
with `tools/game/crowd_profile.py`. Build with `xmake f -m releasedbg --toolchain=msvc --tracy=y -y` (back with
`--tracy=n`), lift hdtSMP64's throttles as above, load `claude_monk_robes` (the default camera suits it; pass `--camera`
elsewhere) and run it under a perf-test lock with `--tracy-tools` pointing at `capture/Release/tracy-capture.exe` and
`csvexport/Release/tracy-csvexport.exe`, built from Tracy v0.15.0 (protocol 83, the plugin's client). One launch measures,
from one overhead camera, the empty scene and a crowd of 30 that it checks is claimed, on screen and dancing:

- `floor` claims every rig and steps one, so neither plugin simulates the crowd. What `hdt` and `port` add over it is each
  plugin's physics cost for the same rigs; compare those, not frame times from different launches.
- `noContacts` drops the contact passes. When it is much faster than `port`, the GPU contact work is on the frame's critical
  path; when it is not, the frame waits on the main thread.
- The main-thread cost is Tracy's `SmpPhysics::Step` zone. The status `totalStepMicroseconds` times only part of each claim
  and reads a third of it.
- Zones nest, and a `ZoneNamedN` lasts to the end of its scope, so take a zone's own time by subtracting the zones inside
  it. To split a zone, add temporary ones (`ZoneScopedN`), measure, and take them out again.

Costs found this way, so look for them first: a check that compiles or hashes a shader every frame, vectors sized to every
claim's slots allocated anew each frame (large blocks fault their pages in each time; keep them as members), and a loop
over every claim or every skin run once per claim.

## Open work

- Re-baseline `smp_parity_baseline.json` (`smp_parity_e2e.py --update-baseline`).
- Not covered by any suite: Menu Framework page rendering, the Ready Weapon gate, haptic feel, real controller mappings, the
  invisible-actor rule (`Spell.Cast`, `Spell.RemoteCast`, `Actor.DoCombatSpellApply` and the console cast all left the player's
  active effects unchanged on SE, so no suite can make an actor invisible).
- `WindStrength` defaults to 6 (hair moves about as far as under hdtSMP64's default in a storm); one strength serves hair
  and cloth, each bone's drag capped at 400 units/s^2.
