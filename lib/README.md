# Box3D

Box3D, Erin Catto's 3D physics engine, ported to AnimaScript. It keeps Box3D's C API names, and its results match
native Box3D bit for bit.

![A ball knocking over a pyramid of boxes](artboard://Pyramid)

- **[Live demo](https://box3d-demo-wlepqf.rive.to)**: eight interactive scenes in the browser.
- **[Source, examples and notes](https://github.com/luigi-rosso/box3d-as)** on GitHub.
- **[API list](https://github.com/luigi-rosso/box3d-as/blob/main/docs/api.md)**: every function and the module that
  defines it.

## What's in it

- Spheres, capsules, convex hulls, triangle meshes, height fields and compounds
- All nine joint types
- Stacking, sleeping, continuous collision and bullets
- Sensors, contact events, ray casts, shape casts and overlap tests
- A character mover
- Parallel calls that spread a step over several cores, with the same results at any count

Debug draw, recording and replay, and file IO are left out.

## Quick start

Add the library to your project:

```sh
rive library add @rive/box3d
```

Then drop a box on the ground:

```ts
import { b3Body_GetPosition, b3CreateBody, b3CreateHullShape, b3CreateWorld, b3DefaultBodyDef, b3DefaultShapeDef,
	b3DefaultWorldDef, b3DestroyWorld, b3MakeBoxHull, b3Vec3, b3World_Step, b3_dynamicBody } from "lib:box3d/box3d";

let worldId = b3CreateWorld(b3DefaultWorldDef());

let groundDef = b3DefaultBodyDef();
groundDef.position = b3Vec3(0.0, -1.0, 0.0);
let groundId = b3CreateBody(worldId, groundDef);
b3CreateHullShape(groundId, b3DefaultShapeDef(), b3MakeBoxHull(10.0, 1.0, 10.0).base);

let bodyDef = b3DefaultBodyDef();
bodyDef.type = b3_dynamicBody;
bodyDef.position = b3Vec3(0.0, 4.0, 0.0);
let bodyId = b3CreateBody(worldId, bodyDef);
b3CreateHullShape(bodyId, b3DefaultShapeDef(), b3MakeBoxHull(0.5, 0.5, 0.5).base);

let timeStep: f32 = <f32>(1.0 / 60.0);
for (let i = 0; i < 180; ++i) {
	b3World_Step(worldId, timeStep, 4);
}
let y = b3Body_GetPosition(bodyId).y; // 0.5: the box rests on the ground
b3DestroyWorld(worldId);
```

- Everything public is in `box3d`. Parallel calls are in `parallel_step`: call `b3World_EnableParallel(worldId, tasks)`.
- As in C, write float constants as `f32`: `<f32>(1.0 / 60.0)`.
- Step with a fixed time step. The `pyramid_example` module, which draws the scene above, shows how.

## License

MIT, like Box3D itself. Box3D is copyright Erin Catto.
