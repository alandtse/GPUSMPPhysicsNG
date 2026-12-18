# The dancing crowd test

How to measure what a build costs against hdtSMP64 on a crowd, without `smp_ab.py`. The script only runs these steps; every
number it uses is here, so the test can be rebuilt by hand or in another language.

## What it answers

For the same characters, how much frame time does each plugin add? Run both in one launch: with the plugin's `Enabled` off
hdtSMP64 simulates everything, with it on the plugin does. Compare builds from separate launches only through that ratio,
never raw frame times (they vary by 1 to 2 ms between launches). Build the old and new DLL with the same toolchain; shaders are
loose files, so deploy the matching `shaders/` folder with each DLL.

## Setup

1. Take the SE lock with `-PerfTest` (other game idle, at most 15 minutes while others wait, one extension). One launch takes
   about 7 minutes, so measure one build per hold.
2. Lift hdtSMP64's throttles in **both** `Data/SKSE/Plugins/hdtSkinnedMeshConfigs/configs.json` and `userConfigs.json`
   (`userConfigs.json` overrides and ships throttled). In the `smp` object set `autoAdjustMaxSkeletons` false,
   `maximumActiveSkeletons` 1000, `budgetMs` 1000, `minCullingDistance` 100000, `minScreenSizePercent` 0. Copy the originals
   first and restore them byte for byte afterwards (compare hashes).
3. Launch SE with the build under test, load the newest `Quicksave0` (the Dragonsreach hall). Do not use a save that prompts
   about missing plugins. Set `GPUSMP_STANDALONE=1` so `tools/hair-tune/ingame.py` routes to the plugin's `gpusmp.actions` tool.
4. The player is not moved: the crowd spawns around the player.

## Steps (devbench, port 8920)

Plugin commands go through `gpusmp.actions` (`invokeCommand`); queries through `invokeQuery`.

1. Warm-up: spawn 5 (`spawnTestCrowd count=5 bases=PERF_CROWD_BASES[:5]`), wait 15 s, for each arm wait until frames exceed
   10 fps, `clearTestCrowd`.
2. Per arm setting, `Enabled=<arm is the plugin>`, `GrabStrands=false`, `MaxClaims=256`, `MaxSimulatedClaims=256`,
   `SimulationDistance=20000`, `MinScreenSizePercent=0`, `WorldGeometry` false, then command `reevaluate`.
3. With the `hdt` arm active: `clearTestCrowd`, then `spawnTestCrowd count=30 bases=(PERF_CROWD_BASES*3)[:30]`
   (`PERF_CROWD_BASES` is in `tools/hair-tune/ingame.py`), wait 10 + 0.5 x 30 s.
4. For the Yue Qingshu Dress: `setTestCrowdArmor name=Qingshu`, wait 20 s; the query `testCrowdReport` must say
   "Test characters wear Yue Qingshu Dress (163 of 167)" or close.
5. `setTestCrowdLoop enabled=true`, `playTestCrowdAnimation idle=''`, wait 2 s; `testCrowdReport` must say
   "Played IdleCiceroDance1 on 30 of 30 test characters".
6. Enable the plugin (`Enabled=true`, `reevaluate`, wait 6 s): claims exist only while it is on.
7. Check the crowd: 30 test characters (form ids from 0xFF000000 up) have a claim in `status.claims`; none has `culledOffscreen`
   or `culledSmall`; at most 3 of 30 stand still between two samples of their right hand relative to their root 3 s apart
   (distance under 2 units). Stop the run if any check fails.
8. Frame the crowd. With c the centroid of the 30 root positions, floor the lowest root z, span the larger of 200 and the
   crowd's x or y extent, yaw = atan2(cx - playerX, cy - playerY): camera `freecam on`, then `drive` to
   x = cx - sin(yaw) x span x 1.3, y = cy - cos(yaw) x span x 1.3, z = floor + span x 1.4, pitch 0.75, yaw = yaw.
   Take a screenshot and look at it: all 30 must be in view, not a wall or table.
9. Measure the arms in the order hdtSMP64, plugin, hdtSMP64. For each: set the arm, wait 6 s, for the plugin turn on
   `gpuPassTiming` (enabled, reset), read the engine frame counter, wait 15 s, read it again; ms per frame is 1000 x 15 /
   (frames). For the plugin also read `status` (`claimCount`, `gpuClaimCount`, `totalStepMicroseconds`) and the
   `gpuPassStats` query (`msPerFrame` per pass), then turn timing off.
10. Turn the camera off, `setTestCrowdLoop enabled=false`, restore the plugin settings, quit with the `qqq` console command,
    restore `userConfigs.json`, release the lock.

Never clear a crowd while physics is being toggled (it crashes the engine in BipedAnim teardown): measure one crowd size per
launch.

## Reading it

- Report the frame time of each arm and the extra over the crowd-free frame for each plugin, with the outfits named.
- The frame has more than one steady state (a longer frame takes more solver steps): record `RigidSolve` calls per frame and
  compare cost per step.
- A run is invalid if the plugin has fewer claims than the crowd has characters, hdtSMP64's frame is near the crowd-free frame
  (its throttle was not lifted), or a build ran on the machine (`cl.exe`, `link.exe`).
- Note beside the result: the save, the build hashes of the DLLs, the hdtSMP64 version, and where the camera stood. `smp_ab.py`
  writes these to `smp_ab_se_scene_<date>_<sizes>.json`.

Earlier results: `docs/PERFORMANCE.md` and the `smp_ab_se_results_*.json` files in this folder.
