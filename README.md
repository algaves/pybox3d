# pybox3d

3D rigid-body physics for Python with hand-written CPython C-API bindings for
`libbox3d`.

![GitHub Last Commit](https://img.shields.io/github/last-commit/algaves/pybox3d.svg?style=flat-square)
![Python - Version](https://img.shields.io/badge/python-%3E%3D3.8-brightgreen?style=flat-square)
![PyPI - Version](https://img.shields.io/pypi/v/pybox3d?style=flat-square)
![Python - Implementation](https://img.shields.io/pypi/implementation/pybox3d?style=flat-square)
![PyPI - Wheel](https://img.shields.io/pypi/wheel/pybox3d?style=flat-square)
![Docs](https://img.shields.io/badge/docs-sphinx-blue?style=flat-square)
![License](https://img.shields.io/badge/license-0BSD-green?style=flat-square)

`libbox3d` is a standalone C11 library with zero Python dependency. `pybox3d`
wraps it directly via the CPython C API (no ctypes, cffi, pybind11, or
nanobind). NumPy (`>=1.24`) is the only runtime dependency.

## Installation

```sh
pip install pybox3d                                    # prebuilt wheel
pip install .                                          # local checkout
pip install git+https://github.com/algaves/pybox3d.git # from GitHub
```

Prebuilt wheels cover Python 3.8-3.15 on:

- **Windows**: x86_64, ARM64 (ARM64 starts at Python 3.9)
- **Linux (`manylinux`)**: x86_64, ARM64, ARMv7, PPC64LE, RISC-V (`rv64gc`)
- **Linux (`musllinux`)**: x86_64, ARM64, ARMv7, PPC64LE, RISC-V
- **macOS**: x86_64, ARM64

ARMv6 and BSD have no wheel platform tag, so `pip` compiles from source there
using a C compiler and CMake.

## Quick Start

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

Full runnable scripts live in [`examples/`](examples/). See
`examples/falling_box_demo.py` for this demo.

## Documentation

The documentation is built with [Sphinx](https://www.sphinx-doc.org/) and
[sphinx-rtd-theme](https://sphinx-rtd-theme.readthedocs.io/):

```sh
uv sync --group docs
uv run sphinx-autobuild docs docs/_build/html  # live-reloading preview at http://127.0.0.1:8000
```

## Development

```sh
uv sync                  # build the C extension and install dev dependencies
uv run pytest -v         # run tests
uv run ruff check .      # lint
uv run ruff format .     # format
uv run mypy              # type-check
```

## Links

- [Documentation](https://algaves.github.io/pybox3d/)
- [Examples](examples/)
- [Changelog](CHANGELOG.md)
- [Roadmap](docs/roadmap.md) and [Issues / Milestones](https://github.com/algaves/pybox3d/issues)
- [Known v1 limitations](docs/limitations.md)

## License

BSD Zero Clause License (0BSD). See [LICENSE.md](LICENSE.md).

---

Copyright (C) 2026 [Algaves](https://github.com/algaves).
