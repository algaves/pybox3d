# Quickstart

## Requirements

- Python 3.8+
- [`uv`](https://docs.astral.sh/uv/)
- A C compiler and CMake (used by `scikit-build-core`)

See [Installation](install.md) for package install options. For local
development:

```sh
uv sync              # build the C extension and install dev dependencies
uv run pytest -v     # run tests
uv run ruff check .  # lint
uv run ruff format . # format
uv run mypy          # type-check
uv run python examples/falling_box_demo.py
```

## First simulation

Drop a dynamic box onto a static ground box:

```python
from pybox3d import RigidBody, Vec3, World

world = World(gravity=(0, -9.81, 0))

ground = RigidBody(Vec3(0, -0.5, 0), Vec3(5, 0.5, 5), mass=0.0)
world.add_body(ground)

box = RigidBody(Vec3(0, 5, 0), Vec3(0.5, 0.5, 0.5), mass=1.0)
handle = world.add_body(box)

for _ in range(300):  # 5 seconds at 60 Hz
    world.step(1 / 60)

print(handle.position.y)  # settles near 0.5
```

`mass=0.0` creates a static body, and `add_body()` returns a world-backed
handle. Read [Tutorials](../tutorials/index.md) for guided walkthroughs, or
[Examples](../examples/index.md) for runnable scripts from `examples/`.

## Working with NumPy

Anywhere the API expects `VecLike` or `QuatLike`, a NumPy array works
directly:

```python
import numpy as np
from pybox3d import RigidBody, World

world = World(gravity=(0, -9.81, 0))
body = world.add_body(
    RigidBody(np.array([0, 5, 0]), np.array([0.5, 0.5, 0.5]), mass=1.0)
)

for _ in range(300):
    world.step(1 / 60)

pos = body.position.to_numpy()     # writable float32 ndarray, shape (3,)
view = np.asarray(body.position)   # zero-copy, read-only view
```

See [NumPy interop](numpy-interop.md) for the conversion rules.

## Documentation

See [Working on the documentation](documentation.md).
