# Live switching between bone cloth and vertex cloth

Goal: for any cloak, cape or banner, flip at run time between the treatment it has today (hdtSMP64's CPU bones or this plugin's GPU bones) and the vertex
cloth, with no reload and no cell change, so the two can be compared on the same mesh in the same scene, and so a mesh that vertex cloth handles badly
falls back by itself. The same switch later carries automatic replacement of existing cloaks and banners.

## What the switch decides

One pure function, `ResolveClothMode(global, shapeOverride, xmlOptIn, detected, clothHealthy)`, returns `Bone` or `Vertex` for a shape.

| Input           | Values                                                                              |
| --------------- | ----------------------------------------------------------------------------------- |
| `global`        | `Off` (never vertex), `OptIn` (XML only), `Auto` (XML or detector)                  |
| `shapeOverride` | none, `bone`, `vertex` (set by command or menu, wins over everything except health) |
| `xmlOptIn`      | the shape has a `<cloth-mesh>` element                                              |
| `detected`      | the detector calls it a cloak, cape or banner (`Auto` only)                         |
| `clothHealthy`  | the vertex path built and has not tripped its NaN or shader guard                   |

`clothHealthy == false` always gives `Bone`; the plugin never leaves a mesh with no treatment. The function is unit tested over the whole table.

## Two levels of "live"

1. **Claim-time switch (first build).** Changing the mode, or a shape override, runs the existing `reevaluate` (`ReevaluateAllActors`), which re-claims every
   loaded actor; the claim reads `ResolveClothMode`. Cost: one hitch, and the cloth starts again from the drawn pose. Needs no new engine hook beyond the
   vertex output itself.
2. **Hot switch (second build).** Both treatments stay registered for a switched shape. The draw-time hook reads an atomic per-shape flag, so the flip lands on the
   next draw. The idle treatment is paused (no GPU cost) or, in a compare mode, simulated in the background so its state is warm.

## State handoff (the part that decides whether a flip pops)

- **Bone to vertex:** seed each cloth particle from the vertex's drawn world position and zero its velocity (the pose-seed rule already used for a new claim,
  branch `fix/seed-reclaimed-pose`, commit a9f06ac). Pin particles come from the XML pins.
- **Vertex to bone:** seed the bone claim from the drawn pose the same way, so the bones start where the cloth was.
- **While vertex owns the mesh:** the shape's bones are not simulated (the bone claim declines them); they follow the animation. Otherwise bone motion
  skins the vertices and the cloth moves twice. This is the rule that needs a decision for banners owned by hdtSMP64's BannerPhysics (see Risks).

## Controls

- Devbench commands on the existing `gpusmp.actions` tool: `setClothMode mode=off|optin|auto`, `setClothShape shape=<name> mode=bone|vertex|auto`,
  `clearClothShapes`; `status` lists each shape, its resolved mode, its health and the last switch.
- Menu Framework page: the global mode and the per-shape list with a bone/vertex toggle (enabled only when the shape has a claim).
- Settings (ini): `ClothMode`, default `OptIn`, so nothing changes for anyone until a mesh carries `<cloth-mesh>`.

## Failure and safety

- A shader compile or D3D failure marks cloth unhealthy for the session and every shape resolves to `Bone`.
- A NaN or non-finite particle (the kernels guard it) restores the last good positions and counts a strike; three strikes mark that shape unhealthy.
- Switching 1 000 times in a row must leave GPU memory and claim counts flat.

## Detector (Auto mode only; not in the first build)

Opt-in comes first because `IsClothRig` and `IsClothClaim` match skirts, not capes. Auto adds `IsCloakLike`: a single skinned BSTriShape with a dismember
instance whose bone chain hangs from the shoulder or neck, or a prop mesh named by a configurable list; tested against the shipped cloak, cape and banner
meshes before it is allowed to default on.

## Build order, each step gated

0. Fix the review findings (done in b55e2ac and 25d50d0). Gate: full suite green.
1. Wire a cloth claim: `<cloth-mesh>` to `ClothSolverMesh`, GPU dispatch per frame, particle state per claim. Gate: unit tests plus a GPU harness test of the claim.
2. Vertex output: the DrawPartition hook (vtable slot 0x25), SE and AE address check, the `DynamicVBFrameCache` interplay. Gate: a cloak visibly moves on VR.
3. Claim-time switch and `ResolveClothMode`, commands, status. Gate: switch both ways 20 times in game, no crash, bones pose continuous across the flip.
4. Hot switch and the handoff seeds. Gate: pop at the flip under a set distance, measured by `cloth_e2e.py`.
5. Detector and Auto. Gate: correct on every shipped cloak, cape and banner, no false positive on armor.
6. Evidence: 30 cloaks, bone against vertex against hdtSMP64, frame time (VR 11.1 ms, flat 16.7 ms), fold and curvature comparison per the spec.

## Risks and open decisions

- Banners are props. With hdtSMP64 2.3.0 installed its BannerPhysics owns them; we can only take one by claiming `MeshKind::Prop` after `setMeshOwnerKinds`.
  Decided: cloaks and capes only for now; banners stay with BannerPhysics, because one mesh can't be moved by both. Banners can be revisited once cloaks work.
- Does the flip keep the cloth's motion (handoff) or restart at rest? Handoff is better to look at and harder; a restart is acceptable for the first build.
- Granularity: per shape (this plan) or per actor. Cloaks come in one piece per actor, so the two agree; armor with several shapes does not.
- The hook sits in the engine's draw path: a wrong flag read is a visible glitch, a wrong hook is a crash. It is reviewed and tested on SE and VR before step 3.
