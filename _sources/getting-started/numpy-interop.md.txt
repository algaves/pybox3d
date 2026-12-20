# NumPy interop

`pybox3d` requires NumPy (`>=1.24`). `Vec3` and `Quat` convert to and from
NumPy arrays at the API boundary; there are no batched or array-valued `World`
or `RigidBody` methods.

## Passing arrays in

`Vec3` and `Quat` store `float32` (`b3_real`). Any parameter typed `VecLike`
or `QuatLike` accepts a NumPy array directly:

```python
import numpy as np
from pybox3d import Quat, RigidBody, Vec3, World

world = World(gravity=(0, -9.81, 0))
box = RigidBody(
    np.array([0, 5, 0], dtype=np.float32),
    np.array([0.5, 0.5, 0.5]),
    mass=1.0,
)
body = world.add_body(box)

body.apply_impulse(np.array([1, 0, 0]))
Quat.from_axis_angle(np.array([0, 1, 0]), 1.0)
```

`Vec3.dot()`, `Vec3.cross()`, and `Quat.rotate_vec3()` accept arrays as well:

```python
Vec3(1, 0, 0).dot(np.array([0, 1, 0]))  # 0.0
```

## Zero-copy reads

Both types expose their internal storage via the buffer protocol, so
`np.asarray()` returns a zero-copy, read-only view:

```python
v = Vec3(1, 2, 3)
arr = np.asarray(v)       # shape (3,), dtype float32
np.shares_memory(arr, v)  # True
arr.flags.writeable       # False
```

Writes are blocked because `Vec3.x`, `.y`, and `.z` enforce the non-finite
guard (rejecting `NaN` and `Inf`). A writable view would bypass it.
`bytes(v)`, `memoryview(v)`, and `array.array("f", v)` use the same protocol.

`Quat` behaves the same way with shape `(4,)` ordered `(x, y, z, w)`.

## Copying out

Use `to_numpy()` to get a writable copy. Mutating the returned array does not
change the source object:

```python
v = Vec3(1, 2, 3)
arr = v.to_numpy()  # float32, shape (3,), writable
arr[0] = 99.0
v.x                 # still 1.0
```

## Building from an array

`from_numpy()` is the explicit constructor counterpart:

```python
Vec3.from_numpy([4, 5, 6])
Quat.from_numpy(np.array([0, 0, 0, 1]))
```

## Precision

Internal storage is `float32` (`b3_real`). Passing `float64` arrays works;
values are read as Python floats during conversion.

See [Vec3](../reference/classes/vec3.md#numpy-interop) and
[Quat](../reference/classes/quat.md#numpy-interop) for method signatures.
