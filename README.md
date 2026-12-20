# pybox3d

3D rigid-body physics for Python, wrapping the standalone C11 library
`libbox3d` via the CPython C API.

![PyPI - Version](https://img.shields.io/pypi/v/pybox3d?style=flat-square)
![Python - Version](https://img.shields.io/badge/python-%3E%3D3.8-brightgreen?style=flat-square)
![PyPI - Wheel](https://img.shields.io/pypi/wheel/pybox3d?style=flat-square)
![Docs](https://img.shields.io/badge/docs-sphinx-blue?style=flat-square)
![License](https://img.shields.io/badge/license-Zlib-green?style=flat-square)

NumPy (`>=1.24`) is the only runtime dependency. Prebuilt wheels cover Python
3.8–3.15 across Windows, Linux, and macOS.

**Read the documentation:** <https://algaves.github.io/pybox3d/>

## Install

```sh
pip install pybox3d
```

For source installs, platform coverage, and NumPy interoperability, see the
[installation guide](docs/getting-started/install.md).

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

## Documentation

- [Documentation](https://algaves.github.io/pybox3d/) — full API reference and guides
- [Tutorials](docs/tutorials/index.md) and [examples](examples/)
- [Known limitations](docs/limitations.md)
- [Roadmap](docs/roadmap.md) and [Issues](https://github.com/algaves/pybox3d/issues)
- [Contributing](CONTRIBUTING.md)
- [Changelog](CHANGELOG.md)

## License

[zlib License](LICENSE.md). See [NOTICE.md](NOTICE.md) for attribution and
non-affiliation details.
