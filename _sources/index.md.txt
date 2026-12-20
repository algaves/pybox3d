# pybox3d

`pybox3d` provides CPython C-API bindings for `libbox3d`, a small pure-C 3D
physics library with zero Python dependency. The binding is written directly
against the CPython C API without ctypes, cffi, pybind11, or nanobind.

- **`Vec3` / `Quat`**: float32 vectors and quaternions with `to_numpy()` /
  `from_numpy()` and a zero-copy, read-only buffer protocol for
  `np.asarray()`. See [NumPy interop](getting-started/numpy-interop.md).
- **`Box3D` / `Sphere` / `Capsule` / `ConvexHull` / `Compound` /
  `TriangleMesh` / `HeightField`**: 3D shapes with containment, overlap (exact
  SAT for box-vs-box, GJK/EPA otherwise), and raycast queries.
  `TriangleMesh` and `HeightField` are static level geometry.
- **`RigidBody` / `World`**: impulse-based rigid-body dynamics with a
  sort-and-sweep broad phase, per-body sleeping, contact begin/end events,
  AABB/raycast queries, and `snapshot()` / `restore()`.
- **`DistanceJoint` / `Joint`**: nine joint kinds (Distance, Spherical,
  Revolute, Prismatic, Weld, Motor, Wheel, Filter, and Parallel).
- **`CharacterMover` / Debug Draw**: kinematic move-and-slide controller and
  wireframe/contact/anchor debug data.

The Python package has one runtime dependency: NumPy (`>=1.24`).

Start with [Installation](getting-started/install.md) or
[Quickstart](getting-started/quickstart.md). Check
[Known limitations](limitations.md) for deliberate v1 scope cuts, and
[Roadmap](roadmap.md) for how ongoing work is tracked.

```{toctree}
:maxdepth: 2
:caption: Getting started

getting-started/install
getting-started/quickstart
getting-started/numpy-interop
getting-started/documentation
```

```{toctree}
:maxdepth: 2
:caption: Tutorials

tutorials/index
tutorials/falling-box
tutorials/pendulum
tutorials/joint-chain
tutorials/dumbbell
tutorials/joint-types
tutorials/character-mover
tutorials/debug-draw
```

```{toctree}
:maxdepth: 2
:caption: Examples

examples/index
examples/falling-box
examples/pendulum
examples/joint-chain
examples/dumbbell
examples/joint-types
examples/character-mover
examples/debug-draw
```

```{toctree}
:maxdepth: 2
:caption: Reference

reference/modules/pybox3d
reference/classes/vec3
reference/classes/quat
reference/classes/box3d
reference/classes/sphere
reference/classes/capsule
reference/classes/convexhull
reference/classes/compound
reference/classes/trianglemesh
reference/classes/heightfield
reference/classes/rigidbody
reference/classes/distancejoint
reference/classes/joint
reference/classes/world
reference/classes/worldsnapshot
reference/classes/charactermover
reference/classes/contactinfo
reference/classes/rayhit
reference/functions/vec3
reference/functions/quat
reference/functions/box3d
reference/functions/sphere
reference/functions/capsule
reference/functions/convexhull
reference/functions/compound
reference/functions/trianglemesh
reference/functions/heightfield
reference/functions/rigidbody
reference/functions/distancejoint
reference/functions/joint
reference/functions/world
reference/functions/worldsnapshot
reference/functions/charactermover
```

```{toctree}
:maxdepth: 1
:caption: Project

limitations
roadmap
changelog
```
