# Vertex cloth cost, SE, 2026-12-18

Build `cf35403` (branch `feat/cloth-xpbd-reference`), SE, hdtSMP64 4.2.0, test save `claude_jiggle` in Dragonsreach, a
crowd of 10 characters each wearing the cape "Cape - Black Burlap" (674 particles, 504 pinned, 3520 edges), run under a
perf-test lock. Frame time is wall time over the engine's frame counter; pass times come from `gpuPassStats`.

| Arm                   | Frame   | ClothXpbd GPU/frame | ClothVertexOut GPU/frame |
| --------------------- | ------- | ------------------- | ------------------------ |
| cloth off             | 11.5 ms | -                   | -                        |
| cloth on, drawing off | 64.3 ms | 44.3 ms             | -                        |
| cloth on, drawing on  | 64.4 ms | 44.4 ms             | 0.043 ms                 |
| cloth off again       | 11.8 ms | -                   | -                        |

The solver costs 4.4 ms per cape per frame, against a 16.7 ms flat budget, so ten capes are 2.6 frames of GPU time.
The vertex output pass is negligible. The cost is most likely dispatch count rather than arithmetic: each cape
issues 4 substeps of predict, lambda reset, 6 iterations of one dispatch per colour batch plus tethers, and velocity,
each with its own constant-buffer update, for a few hundred dispatches over a few hundred particles. Not profiled
below the pass level.

Cloth is opt-in per mesh (`ClothMode` 1 with a `<cloth-mesh>` entry or `setClothShape`), so a default install is
unaffected. Do not enable it by default before the solve is restructured, for example into one dispatch per substep
or per frame with the iterations inside the kernel.

## One dispatch per cloth, 2026-12-19

Build `7d5695f`, same scene and method (`cloth_perf_se_2026-12-19.json`). The frame-time baseline drifted between
launches (cloth off read 17.5 ms and 18.9 ms this time against 11.5 ms), so read the difference to cloth off and the
pass time, not the absolute frame.

| Arm                   | Frame   | Over cloth off | ClothXpbd GPU/frame |
| --------------------- | ------- | -------------- | ------------------- |
| cloth off             | 17.5 ms | -              | -                   |
| cloth on, drawing off | 19.9 ms | +2.4 ms        | 5.97 ms             |
| cloth on, drawing on  | 19.6 ms | +2.1 ms        | 5.91 ms             |
| cloth off again       | 18.9 ms | -              | -                   |

The solver pass fell from 44.3 to 5.9 ms for ten capes (7.5x), 0.59 ms per cape; the frame cost over cloth off fell
from about 53 ms to about 2 ms. The kernel is `ClothSolveFrame`, one 256-thread group per cloth, pins in one buffer
and the batch ranges in one table. Group sizes 512 and 1024, and one dispatch for all cloths, are not yet measured.

Group size sweep, same scene, `ClothXpbd` pass for ten capes (cloth on, drawing off): 256 threads 6.0 and 5.7 ms
(two runs), 512 threads 5.5 ms, 1024 threads 5.6 ms. The spread between sizes is no larger than the spread between
two runs of 256, so the size stays 256. Frame time over cloth off was about 6 ms in that launch, equal to the pass:
the ten capes run one after another on the GPU, which is the case for one dispatch for all cloths.

## Every cloth in one dispatch, 2026-12-19

Build `3931ace`, same scene (ten 674-particle capes, SE, perf lock). One thread group per cape in a single dispatch:
the `ClothXpbd` pass reads 1.27, 1.28, 1.23 and 1.26 ms for the ten capes (drawing off and on, in two runs of the
script in one launch), 0.13 ms per cape, against 5.9 ms with one dispatch per cape and 44.3 ms with a dispatch per stage.
That is 35 times the original per cape and 4.7 times stage 1; the ten capes now cost about as much as two did in stage 1.
`ClothVertexOut` stays 0.05 ms.

Frame time is not reported: in this launch every arm, cloth off included, read 81 to 85 ms for reasons outside the cloth
passes (Open Shaders was recompiling), so the pass time is the measurement. All ten claims were healthy and drawing with
sensible bounds and speeds after the run.

## Live normals, 2026-12-19

Build `29292e1`, same scene. The `ClothVertexFrames` pass, which rewrites normals, tangents and bitangents after the
position pass, costs 0.10 ms a frame for the ten capes; `ClothVertexOut` stays 0.05 ms and `ClothXpbd` 1.34 ms. All ten
capes accepted the frames layout (empty `framesReason`). Frame time is not reported (Open Shaders was compiling).

## Contacts, air and cloak pins, 2026-12-20

Build `65729e4`, SE, ten capes (1039 particles each, 711 pinned) in Dragonsreach, perf lock, `cloth_perf_se_2026-12-20.json`.
Here the frame time is valid (cloth off read 14.7 and 15.2 ms).

| Arm                  | Frame   | Over cloth off | ClothXpbd GPU/frame |
| -------------------- | ------- | -------------- | ------------------- |
| cloth off            | 14.7 ms | -              | -                   |
| cloth on, no draw    | 17.8 ms | +3.1 ms        | 3.15 ms             |
| cloth on, drawing on | 17.9 ms | +3.2 ms        | 3.10 ms             |
| cloth off again      | 15.2 ms | -              | -                   |

Ten capes cost 0.31 ms of GPU each, against 0.13 ms in `3931ace`, and push the frame from 14.7 to 17.9 ms, past the
16.7 ms flat budget. With `ClothColliders` off the pass reads 2.19 ms, so the contacts cost about 0.9 ms of it and
the rest of the growth, 1.34 to 2.2 ms, is the solve itself (air on every face, pins moved through the substeps, stiffer
bend). The split between those three was not isolated. `ClothVertexFrames` 0.10 ms and `ClothVertexOut` 0.05 ms
are unchanged.

## Where the pass time goes, 2026-12-20

SE, perf lock, `ClothMode` 2 (every cloak is cloth; the "off" arm of the script still ran the instances, so both arms
are cloth on and differ by noise, about 0.4 ms). `ClothXpbd` GPU ms per frame, test crowd plus the two NPC cloaks:

| Cloths | before `c1f0ded` | after `c1f0ded` |
| ------ | ---------------- | --------------- |
| 3      | 2.79             | 2.78            |
| 12     | 3.00             | 3.02            |
| 22     | 3.16             | 3.20            |

- The pass is flat in the number of cloths (3 to 22 cost 2.8 to 3.2 ms): it is the time of one cape's chain, because
  each cape is one thread group and the groups run side by side. Ten capes do not cost ten times one.
- The free-particle list and the barriers left out (`c1f0ded`) changed nothing measurable.
- With every solve body skipped but the loops and barriers kept, the pass reads 0.21 ms (12 cloths). The barrier chain
  and loop rounds are therefore cheap; the time is in the bodies.
- With only the edge and tether solves running (air and contacts skipped) it reads 2.0 to 2.5 ms, so edges and tethers
  are about two thirds of the pass and air plus contacts about 0.6 to 1.0 ms.

So the cost is the dependent global loads of the edge solve (two 48-byte particle records and a lambda per edge, about 24
solves of each of 5766 edges per frame per cape), run by 256 threads. The next lever is keeping the solve's working
set (position and inverse mass, 16 bytes a particle) in groupshared memory, not fewer barriers.

### Groupshared copy of the solve's particles: no gain (reverted)

Copying each particle's position and weight into groupshared memory once per substep and solving the edges and tethers
there (`7caec0b`, reverted by `231bd62`) left the pass at 3.2 ms for 3 cloths, 3.2 to 3.3 ms for 12 and 3.4 ms for 22,
against 2.8, 3.0 and 3.2 ms without it. The edge solve is not waiting on the device-memory loads; the dependent chain of
edge colours is the limit, not the memory it reads.

### Tracy GPU timeline of the ten-cape scene, 2026-12-20

Tracy D3D11 zones (`--tracy=y`), 10 s capture, 12 cloths, 61 frames/s (16.4 ms), perf lock. Per frame, the plugin's GPU
passes run one after another: `RigidSolve` 3.9 ms (two steps), `RigidContact` 1.3, `ClothXpbd` 3.06 (one dispatch),
`ClothTriangles` 0.5, the rest under 0.5. In one traced frame `ClothXpbd` starts 0.11 ms after `RigidSolve` ends: the
cloth pass does not overlap the rigid passes. It is ten thread groups of 256 threads, so the GPU is mostly idle during
it, and its cost is the length of one cape's chain (see above), not its width.

Each edge solve is a chain of dependent device loads: `batchEdges[i]` then `edges[index]` then the particle records and
`lambdas[edge]`. The groupshared copy removed only the particle level of that chain, which is why it gained nothing.
Untried: edges stored in batch order with their lambda in the same record (two levels, not four), and loading the next
batch's records before the barrier.

### Edges and tethers in batch order: about 3%

With the edges and tethers stored batch by batch (`8b6bd89`), so each solve reads `edges[slot]` and `lambdas[slot]` side
by side with no `batchEdges` indirection, `ClothXpbd` reads 2.68 to 2.74 ms for 3 cloths, 2.89 to 2.91 ms for 12 and 2.92
to 3.04 ms for 22, against 2.78, 3.00 and 3.16 ms before: a gain of 0.1 to 0.2 ms. Four dependent loads became two and
the pass barely moved, so load latency is not what bounds it either. What remains is the number of dependent steps
(substeps x iterations x colours) each run by a mostly idle GPU.

### Fewer substeps and iterations, offline sweep, 2026-12-20

`[solve-probe]` (GPU solver on WARP, swing limit off, air on, bend 5e-5): a cloak through the run stride and a 720
degree/s turn, for each substeps x iterations. Stride creases (mean/most), hem distance behind the body, and creases in
the turn (the baseline is 4 x 6):

| substeps x iterations | stride creases | hem back | turn creases |
| --------------------- | -------------- | -------- | ------------ |
| 4 x 6 (now, 24 steps) | 0.08/4         | 63.9     | 1            |
| 4 x 4 (16)            | 0.08/4         | 64.8     | 1            |
| 4 x 3 (12)            | 0/0            | 65.2     | 2            |
| 4 x 2 (8)             | 0.96/6         | 65.0     | 8            |
| 3 x 4 (12)            | 0.01/1         | 65.9     | 8            |
| 2 x 6 (12)            | 0/0            | 69.0     | 8            |
| 2 x 3 (6)             | 0.01/1         | 69.2     | 11           |
| 1 x 6 (6)             | 0/0            | 75.1     | 16           |

Substeps carry the turn: fewer than 4 folds the hem in the turn at once, and the hem also hangs further back (the air and
the pins act per substep). Iterations do not: 4 x 3 matches 4 x 6 in the stride and gains one crease in the turn. The
pass is a chain of substeps x iterations x colours, so 4 x 3 should take about half of 4 x 6's time; not yet measured in
the game.

### Four iterations instead of six: -0.65 ms of the pass

`kClothIterations` 6 to 4 (4 x 4 steps). `ClothXpbd` GPU ms per frame, SE, perf lock: 3 cloths 2.68-2.74 to 2.10-2.13; 12
cloths 2.89-2.91 to 2.21-2.32 (two runs); 22 cloths 2.92-3.04 to 2.64-2.80. The frame time stayed 16.1-16.5 ms (the
cloth pass is not the frame's limit here), and one launch's first run read a stalled 31 ms frame average with the same
pass times, so it was repeated. The pass fell about a fifth, less than the third the step count predicts: the fixed
costs (air, contacts, the pin and write-back loops) do not scale with iterations.

### Cloth dispatched before the final rigid solve: no overlap (not kept)

Tried: `SubmitFrame` calls a hook once the final rigid step's surfaces are built, and the cloth claims prepare and
dispatch there, ahead of that step's `RigidPredict`/`RigidSetup`/`RigidSolve`, so the driver could run the cloth pass
beside the rigid solve. The cloth pass reads only the surfaces, not the rigid solve's output. SE, perf lock, ten capes,
timers off, `ClothMode` 0 against 2, frame ms:

| build  | cloth off        | cloth on         | cost of cloth |
| ------ | ---------------- | ---------------- | ------------- |
| before | 13.4, 13.6, 13.9 | 17.1, 17.3, 17.5 | 3.6-3.7 ms    |
| hook   | 13.1, 13.3, 14.0 | 16.8, 16.9, 16.9 | 3.0-3.8 ms    |

The cloth's frame cost is 3.6 ms with the pass at 2.2: the rest is the vertex and triangle passes, the pin and wind
prep and the draw. The hook saved at most about 0.3 ms, inside the run-to-run spread, so the D3D11 driver does not run
the two dispatches together. Reverted; the change was not committed.

### Dead edges dropped, colouring by free ends: -0.9 ms of the pass

A bounded debate (Fable 5.2 against Gemini Helium, judged by DeepSeek v4.1) ranked this first: an edge between two
pinned particles still loaded its record and both particles before returning, and a pinned particle forced extra colours
though nothing writes it. `ColorClothPairs` now leaves out pairs of two fixed ends and lets a fixed end share a colour.
The claim log reports the result for the test crowd's cloak: 2384 of 3520 edges kept in 17 batches, 409 tethers in 1
batch (was one batch per tether sharing an anchor), 265 of 674 particles fixed.

`ClothXpbd` GPU ms per frame, SE, perf lock, 4 x 4 steps: 3 cloths 2.10-2.13 to 1.12-1.28; 12 cloths 2.21-2.32 to
1.41-1.50; 22 cloths 2.64-2.80 to 1.65. One launch each way, so the ten-cape frame cost (3.6 ms before) is not yet
re-measured. The cloth host's air parity test now compares after 6 frames, not 60: quadratic drag amplifies float noise
and the two solves differ by 0.2-15 units after 60 frames whichever colouring is used, but by under 0.05 in the first 2.

### Squeeze query between contacts: +0.4 to +0.5 ms of the pass, 2026-12-20

`08b437b` runs a second contact query after each push, so a particle squeezed between the head and the back gear settles
between them. Player cloak `maxSpeed` fell from a median of about 44 to 8-11 units/s with it. `ClothXpbd` GPU ms per
frame, SE, perf lock, cloth arm on, three shaders swapped by `reloadSolverShaders` in one launch (BG3 was closed; an
earlier run with it open read 28-57 ms frames and was discarded):

| Cloths | before `08b437b` | full second query | second query on surfaces only |
| ------ | ---------------- | ----------------- | ----------------------------- |
| 3      | 0.91             | 1.33              | 1.10                          |
| 12     | 1.20             | 1.63              | 1.55                          |
| 22     | 1.40             | 1.92              | 1.98                          |

The squeeze costs 0.4 to 0.5 ms, 3% of a 16.7 ms frame. Skipping the colliders and the world in the second query saves
nothing at 22 cloths: the cost is the surface walk. Gating the second query on the first contact's depth (more than a
fraction of the reach) cut no measurable time and raised the cloak's median `maxSpeed` to 23 units/s at 0.5 and 14-23 at
0.2, because the squeezed particles are the ones a shallow first contact misses. Neither variant is kept.

### Next, in the debate's order

The debate's ranking (Fable 5.2 against Gemini Helium, judged by DeepSeek v4.1) after the dead-edge change: air computed
once per frame per face (0.2-0.4 ms), fewer particles by leaving interior pinned vertices as plain skinned (0.1-0.2 ms in
the pass), 512 threads again now that batches are smaller, and distance or sleep LOD last (it does not shorten the
nearest cape's chain). Not yet tried, except the first.

Air once per frame per face is dropped. Skipping air entirely, its upper bound, did not make the pass faster in the same
launch (3/12/22 cloths: 1.17/1.71/1.92 ms with air, 1.80/2.24/2.50 ms without; run-to-run noise is about 0.5 ms), so
there is nothing for it to save.

### Skipping the bone solve of cloth-drawn cloaks: under 0.4 ms of the pass, 2026-12-21

A cloak drawn as vertex cloth still goes through the bone solver and its contact passes. An experiment build (`5c2b2a0` plus
a switch, not committed) left all 12 cloak claims out of both. SE, perf lock, one launch, arms alternated, GPU ms per frame:

| Arm              | RigidSolve | ContactPasses | ContactSpheres | ClothXpbd  |
| ---------------- | ---------- | ------------- | -------------- | ---------- |
| bones solved     | 4.05, 4.27 | 1.29, 1.26    | 0.24, 0.23     | 1.89, 1.78 |
| bones not solved | 3.88, 3.93 | 1.33, 1.27    | 0.14, 0.12     | 1.78, 1.87 |

The rigid solve runs one group per island, so its length is that of the longest one, and the cloaks are not it: taking them out
saved about 0.25 ms of `RigidSolve` and nothing of the contact passes. Frame time is not reported: other load took it from 16 to
between 23 and 41 ms in both arms during the launch. Not worth the work of posing the collar, the hair's cape contact and the
rig's other meshes without the solved bones.

### Positions in group memory for the whole frame: 0.27 ms of the pass, 2026-12-22

`ClothXpbdLocalCS.hlsl` keeps each cloth's positions and inverse masses in group memory from the first substep to the last. The
first attempt (`7caec0b`, reverted in `231bd62`) copied them every substep and gained nothing. A cloth over 1408 particles does
not fit the 32 KB and puts the frame's cloths on the device memory kernel.

SE, perf lock, 12 capes, one launch, arms alternated, `ClothXpbd` GPU ms per frame:

| Kernel        | samples          |
| ------------- | ---------------- |
| device memory | 2.11, 2.09, 2.13 |
| group memory  | 1.84, 1.87, 1.83 |

Frame time does not show it: over ten alternated pairs the group memory arm was 0.19 ms slower, with a standard error of 0.37.
In the `[clothbench]` test on the same card both kernels leave every particle in the same place, and 12 cloaks take 0.34 ms
instead of 0.41.

### Turning a lagging cloak back: no measurable cost, 2026-12-22

Free cloth takes none of its wearer's turn, so a fast turn can leave a cloak hanging on the wearer's front. Once per frame, when
the middle of the free cloth is more than 0.7 rad round the spine from where it rests, the solve turns all of it back by the
excess, at most 20 rad/s. It is off for cloth that wraps the wearer and for a wearer who is not upright.

Offline (`[aboutface]`, 180 degree turns in 0.05 to 0.4 s, standing or at 300 units/s, 20 turns, WARP):

|                                                   | without | with   |
| ------------------------------------------------- | ------- | ------ |
| time with over 20% of the free cloth in front     | 5.8 s   | 0.18 s |
| turns that end with the hem in front              | 1       | 0      |
| turns that end with an edge stretched 10% or more | 10      | 10     |

A straight run comes out bit-identical. `[clothbench]` on the graphics card, 12 cloaks: 0.341 and 0.339 ms without, 0.337 and
0.332 with. The creases left under the collar by a sharp turn are not solved by this.

In game (SE, ShorsStone, rounds of 8 to 10 bandits fighting the player, killed after each round), the side check counted the
cloaks that hung on the wrong side of their pins:

| Run | without, wearer alive | with, wearer alive | without, dead | with, dead |
| --- | --------------------- | ------------------ | ------------- | ---------- |
| 1   | 3 of 23               | 0 of 20            | 3             | 3          |
| 2   | 2 of 7                | 0 of 2             | 0             | 0          |
| 3   | 2 of 15               | 0 of 16            | 4             | 3          |
| all | 7 of 45               | 0 of 38            | 7             | 6          |

Fisher's exact test on the living wearers gives p = 0.011, one-sided. Some cloaks are rebuilds on the same wearer, so the counts
are not fully independent. Run 1 switched the turn-back by round and its deaths were dated from the script's timing; runs 2 and 3
switched it by wearer and logged them. Run 2 stopped after one round when the game crashed as the script deleted the bandits. A
further run at one frame every two seconds, with other builds loading the machine, is left out. A dead wearer is not upright,
so the turn-back is off for it.

## A crowd against hdtSMP64, SE, 2026-12-22

30 dancing characters in Dragonsreach under one overhead camera, perf lock, one launch per 15 minute hold or less, arms in the
order hdtSMP64, ours, floor, ours, hdtSMP64, 9 s each. hdtSMP64 4.3.0 with its crowd limits lifted in `configs.json` and in
`userConfigs.json`; both plugins at 32 iterations and a 90 Hz step. The floor claims every rig and steps one, so neither plugin
simulates the crowd. The build is the cloth branch merged with every open pull request. Frame time in ms:

| Outfit                 | floor | ours       | hdtSMP64   | ours adds | hdtSMP64 adds |
| ---------------------- | ----- | ---------- | ---------- | --------- | ------------- |
| mixed gear, 123 rigs   | 17.9  | 23.0, 22.7 | 59.9, 60.6 | 5.0       | 42.4          |
| the same with 30 capes | 20.6  | 27.2, 24.9 | 67.0, 65.2 | 5.5       | 45.5          |
| Yue Qingshu Dress, 132 | 23.6  | 27.8, 26.8 | 63.6, 69.1 | 3.7       | 42.8          |

With the 30 capes on the bone solver instead of cloth the frame is 26.0 ms, against 26.1 with cloth, so the cloth solver's cost
does not show in the frame here; two samples of the same arm differ by up to 2.2 ms. At these frame times hdtSMP64 is at its
limit of four steps a frame and drops the rest. With its default limits it simulates at most ten rigs, so its frame is much
shorter there: this compares the cost of the same work, not what a player sees at the defaults.

## Ground under the capes and more substeps in long frames, SE, 2026-12-31

A cape vertex passes the thin band in which worn armor pushes it back when a substep is long, so a cape put on at a low frame rate
stayed under the shoulder plates. A frame is now solved in 240 substeps a second: 4 at 60 frames a second and above, at most 12.

30 dancing characters in cloaks, 153 rigs, the same protocol as above, two samples of each arm except the floor. Frame time in ms:

| Build                          | floor | ours       | hdtSMP64   | ours adds | cloth pass |
| ------------------------------ | ----- | ---------- | ---------- | --------- | ---------- |
| ground following, always 4     | 18.6  | 23.4, 23.2 | 65.4, 68.7 | 4.7       | 2.12, 2.07 |
| ground following, 240 a second | 18.6  | 24.2, 24.2 | 64.9, 65.1 | 5.6       | 3.49, 3.65 |

The first row was measured on 2026-12-30. With the ground following off the same launches gave 23.1 and 23.0 ms, then 24.6 and
25.9 ms, so its rays do not show in the frame. At 60 frames a second and above the substeps, and so the cost, are as before.

Points of a cloak under Imperial Light Armor, of about 326 free ones, per dressing:

| Game                            | always 4                | 240 a second     |
| ------------------------------- | ----------------------- | ---------------- |
| SE, 150 ms added to every frame | 90, 102, 104, 115, 122  | 0, 2, 2, 7       |
| VR, about 103 ms a frame        | not counted, 3 of 3 bad | 0, 0, 0, 2, 3, 3 |
