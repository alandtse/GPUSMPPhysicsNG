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
