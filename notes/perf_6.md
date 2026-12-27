# Sixth perf pass: doing less work than C

2026-12-26, branch `beat-native`, rive master 486f2ef869, SIMD artifact on the AOT tier, against native Box3D at
f36d061 with NEON, on an M4 Pro. Bit exact: every trajectory scene matches the native recording, SIMD and scalar.

Earlier passes closed the machine code gap. This one changes how the step works, following ideas in
github.com/Joseluk/bbox3d, so parts of the solver no longer mirror the C.

## Where it stands

Script thread cycles per step, ours over native. One round per scene, so read differences under 3% as noise.

| scene | before | now |
|---|---|---|
| joint_grid | 1.45 | 0.49 |
| rain | 1.13 | 0.67 |
| chains | 1.16 | 0.73 |
| plank_pile | 0.97 | 0.94 |
| village | 1.11 | 0.96 |
| large_pyramid | 1.09 | 0.97 |
| capsule_mesh | 1.11 | 1.01 |
| card_house | 1.15 | 1.02 |
| mesh_drop | 1.15 | 1.03 |
| many_bodies | 1.04 | 1.04 |
| heightfield | 1.14 | 1.06 |
| bullets | 1.30 | 1.32 |

"Before" is bd5f57f for joint_grid, rain, plank_pile, large_pyramid and card_house, and f913235, which already had
the first three changes below, for the rest.

## What changed

- Each joint type has its own sim class, so a joint holds only its own data.
- Relax stores each contact point's separation and the next push and restitution load it.
- Collide leaves recycled contacts to the wide prepare, which updates them four at a time. `b3_simRecycled` marks them.
  The collide only check's stub solver has to flush them too.
- `lib/integrate_wide.as` integrates velocities and positions and finalizes poses four bodies at a time. Bodies with
  motion locks or over a speed limit take the scalar loop. A world with a custom filter or pre-solve callback
  finalizes one body at a time, since a callback inside a sweep may read any body.
- `lib/joint_wide.as` solves spherical and revolute joints four at a time. Each color's joints are sorted by type into
  groups every step. Options are lane masks. What depends only on positions is computed in relax and reused by the
  next substep's warm start and solve. Joints with a force or torque threshold, the overflow color and the other
  joint types stay scalar.

## Tried and dropped

- Caching each contact point's Jacobian: push and relax got 8 to 10% faster, prepare, warm start and store got slower.
  1.014 of the step before it on large_pyramid.
- Computing the contact warm start in relax: warm start halved, relax grew 22%. 1.053 on large_pyramid.

## What is left

- Prepare is 1.4 to 2.2 times native, the largest gap. Keeping contact groups from one step to the next is the fix.
  Joints still run the scalar prepare before their group is filled.
- Pairs is 1.16 to 1.27 times native.
- Collide on meshes is 1.08 to 1.19 times native.
- Store impulses is 1.13 to 1.47 times native.
