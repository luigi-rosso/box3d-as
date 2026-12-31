# Sixth perf pass: doing less work than C

2026-12-26, branch `beat-native`, rive master 486f2ef869, SIMD artifact on the AOT tier, against native Box3D at
f36d061 with NEON, on an M4 Pro. Bit exact: every trajectory scene matches the native recording, SIMD and scalar.

Earlier passes closed the machine code gap. This one changes how the step works, following ideas in
github.com/Joseluk/bbox3d, so parts of the solver no longer mirror the C.

## Where it stands

Script thread cycles per step, ours over native. The two right columns are medians of three rounds.

| scene | before | before collision work | now |
|---|---|---|---|
| joint_grid | 1.45 | 0.42 | 0.42 |
| rain | 1.13 | 0.62 | 0.60 |
| chains | 1.16 | 0.74 | 0.71 |
| plank_pile | 0.97 | 0.94 | 0.94 |
| village | 1.11 | 0.99 | 0.98 |
| large_pyramid | 1.09 | 0.95 | 0.97 |
| capsule_mesh | 1.11 | 1.00 | 0.98 |
| card_house | 1.15 | 1.06 | 1.05 |
| mesh_drop | 1.15 | 1.03 | 0.98 |
| many_bodies | 1.04 | 0.88 | 0.86 |
| heightfield | 1.14 | 1.06 | 0.99 |
| bullets | 1.30 | 1.26 | 1.21 |

Measured 2026-12-27 with other work running, so read differences under 5% as noise. The middle column is 96a0342.
Rain and chains were timed again after the joint prepare below, and heightfield on 2026-12-31 after its triangle fetch.
mesh_drop depends on the steps timed: 0.85 over the first 60 and about 1.0 over 100, once the pile has formed. Steps timed: large_pyramid and joint_grid
60, many_bodies 40, village 80, plank_pile and mesh_drop 100, rain 150, the rest 300.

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

- A contact group whose contacts were all recycled keeps its lanes from the last step (`flags` and `contactIds` on
  `b3ContactConstraintW4`). Prepare then reads no contact points, only the bodies and the group. Store impulses writes
  the recycled separations back. `World.collideIndex` counts collide passes, so a group from an older pass reloads.
- Store impulses reads only the group and writes four contacts at a time with vector stores. It relies on the field
  order of `b3Manifold` and `b3ManifoldPoint`. Scalar builds keep the lane loop. It takes half the instructions it did.
- `lib/hull_axes.as` runs the search for a hull separating axis on v128 lanes. SIMD builds used to run it on
  `b3FloatW4`, four plain floats. On village it takes 540k instructions a step, down from 1,330k, against 470k native.
  Collide there went from 1.31 to 1.09 times native's instructions, and from 1.01 to 0.94 in cycles.
- Tree nodes are 32 bytes as in C, height and shape index sharing a field, and pairs are found with vector overlap tests.
- `lib/pair_set.as` replaces the pair hash set. Each shape has a 128 byte row of its lesser partners. The hash set holds
  compound children and what a full row has no room for.
- Ball joints and hinges are prepared four at a time from their bodies, limits, springs and motors included. Store
  writes back only what is read outside the solver: impulses, the hinge's axis and frames, and the ball joint's swing
  axis and twist Jacobian. `verify/as/joints.as` marks the other prepared fields as not stored on SIMD builds, and
  the scalar build still compares them.
- Hulls keep their side planes, edge directions and edge rows in groups of four (`lib/hull_sides.as`, filled wherever a
  hull is built). A face is clipped only by the sides some corner is beyond. 84% of side clips in village and 66% in
  mesh_drop cut nothing.
- Hull and triangle edge pairs are tested and measured four hull edges at a time, and the winner is worked out again by
  the scalar code. Ties take the pair C meets first.
- Mesh tree walks, the triangle prefilter and hull support searches work on whole vectors.
- The distance search copies only the simplex vertices in use and moves a vertex only when it changes place.
- Single threaded steps use the kept compound children too, which threaded steps already did.
- A tree rebuild sorts 16 byte leaves, a center and a node index, where C has an array each. The partition finds which
  leaves are below the pivot first, as bits, and then makes C's swaps in C's order. Leaves are no longer copied out of
  the old nodes, so `verify/as/tree.as` marks C's leaf copies as not stored.
- Pairs in cycles after both tree changes: village 1.18 to 1.15, mesh_drop 1.11 to 1.07, joint_grid 1.12 to 1.02,
  large_pyramid 0.93 to 0.85.
- Rebuild and refit write a parent's box as two vectors. Compound children are visited without a callback on every path.

Collide in instructions per step, ours over native:

| scene | before | now |
|---|---|---|
| mesh_drop | 1.31 | 1.05 |
| village | 1.52 | 1.23 |
| heightfield | 1.35 | 1.11 |
| capsule_mesh | 1.18 | 1.11 |
| card_house | 1.19 | 1.05 |
| rain | 1.25 | 1.20 |
| chains | 1.22 | 1.17 |
| large_pyramid, many_bodies | 0.54 | 0.54 |

- Height field triangles are fetched four at a time for the box test, and the loop over the ones that pass reads only
  their edges and flags, as meshes already did. The query tests a cell's box before it builds the corners. Thousands of
  instructions per step on heightfield, native, before and now: box test 16.5, 29.8, 13. Fetch 8.7, 17, 8. Query 6.3,
  9.7, 6.5. Colliding a triangle was already level.

- A compound's tree is searched by its own loop, which tests a node with two vector compares, and the compound's inverse
  transform is kept while candidates share it. A tree rebuild splits up to 64 leaves with their bits in a register,
  places two leaves without a stack item, and copies nodes by address. Thousands of instructions per step on village,
  native, before and now: cross pairs 922, 1396, 966. Rebuild 1947, 2371, 1857. Gather moved siblings 55, 107, 62.

- The distance search gets the hull itself and finds support points in the x, y and z rows hulls already keep. The points
  are no longer copied for each query. The simplex is backed up only when a new vertex is added to it.

## Tried and dropped

- Caching each contact point's Jacobian: push and relax got 8 to 10% faster, prepare, warm start and store got slower.
  1.014 of the step before it on large_pyramid.
- Computing the contact warm start in relax: warm start halved, relax grew 22%. 1.053 on large_pyramid.
- Testing a tree query's box against nodes as whole vectors: 1% more pairs instructions on village and 6% more on
  overlap queries. Most tests fail on the first axis, where the scalar test stops.
- Skipping round shapes known to be apart from a hull: not built. C runs the full distance search every step, and
  rounding on a nearly flat simplex can report an overlap, so a margin cannot be proved to agree with it.

- Round shapes against each other four at a time: not built. A pair costs what native's does (295 instructions to 278
  for rain's capsules), and village has about 30 pairs a step.

## What is left

- Store impulses matches native's instructions, and takes 1.04 times its cycles on large_pyramid and 1.28 on
  many_bodies, down from 1.47 and 2.08 in the same run. It probably takes the cache misses on the contacts' points
  that prepare used to. The whole step went from 0.90 to 0.88 and from 0.95 to 0.91. The table above is older.
- Groups keep their place only while the colors before them keep their size. Village keeps 9% of its groups where 37%
  are fully recycled, mesh_drop none of 32%. Prepare is under 3% of the step there in the timed windows.
- Joint and contact prepare takes 1.2 times native's instructions on rain and 1.4 times on chains, down from 2.0.
- Collide in village: a hull against a sphere takes 1,255 instructions to native's 1,140, and against a capsule 2,160
  to 2,110. Collide as a whole takes 1.05 times native's, down from 1.09, but its cycles moved by under 1%. Shape cast
  queries take 1% more.
- Pairs in instructions, ours over native, before and now: village 1.28 to 0.99, mesh_drop 1.13 to 0.93, joint_grid 1.30
  to 1.00, large_pyramid 1.12 to 0.98, rain 1.21 to 1.08. In cycles now: 0.99, 0.94 and 0.87 on the first three.
