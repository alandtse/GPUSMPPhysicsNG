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
