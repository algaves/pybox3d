# Installation

## Requirements

- Python 3.8+
- NumPy 1.24+ (installed automatically as a runtime dependency; see
  [NumPy interop](numpy-interop.md))
- [`uv`](https://docs.astral.sh/uv/) (recommended) or `pip`
- A C compiler and CMake (only needed when building from source via
  `scikit-build-core`)

## Prebuilt wheels

`pybox3d` ships prebuilt wheels for Python 3.8-3.15 on:

- **Windows**: x86_64 (`win_amd64`), ARM64 (`win_arm64`, starts at Python 3.9)
- **Linux, `manylinux`**: x86_64, ARM64 (`aarch64`), ARMv7 (`armv7l`),
  PPC64LE (`ppc64le`), RISC-V (`riscv64`)
- **Linux, `musllinux`** (e.g. Alpine): x86_64, ARM64 (`aarch64`), ARMv7
  (`armv7l`), PPC64LE (`ppc64le`), RISC-V (`riscv64`)
- **macOS**: x86_64, ARM64

:::{note} Windows ARM64 is build-only
There is no ARM64 Windows GitHub Actions runner, so `win_arm64` wheels are
cross-compiled without running tests in CI. The C code has no
architecture-specific paths, but that target is not test-verified in CI.
:::

:::{note} Python 3.8 and 3.9 are end-of-life
Python 3.8 and 3.9 are past upstream end-of-life. `pybox3d` still supports
them, though new projects should use a current Python version. There is no
Windows ARM64 wheel for Python 3.8 (it starts at 3.9), and the Python 3.8
`musllinux` and macOS ARM64 wheels are build-only (NumPy 1.24 has no
`musllinux` wheels, and the Python 3.8 macOS installer is x86_64-only).
:::

:::{note} ARMv6 and BSD are source-install-only
ARMv6 and BSD variants (FreeBSD, OpenBSD) have no prebuilt wheels. Running
`pip install pybox3d` there builds `libbox3d` (portable ANSI C11) and the C
extension from source using a C compiler and CMake.
:::

Installing from a wheel requires no C toolchain:

```sh
pip install pybox3d
```

```sh
uv add pybox3d
```

:::{note} PyPI availability
Wheels are built and published on each GitHub release via
[`cibuildwheel`](https://cibuildwheel.pypa.io/) (see
`.github/workflows/publish.yml`).
:::

## From source

When no wheel matches your platform or Python version, or when installing an
unreleased revision, `pip` and `uv` compile `libbox3d` and `pybox3d._pybox3d`
during installation.

### From GitHub

```sh
pip install git+https://github.com/algaves/pybox3d.git
```

### From a local checkout

```sh
pip install .
```

### With uv

```sh
uv add "pybox3d @ git+https://github.com/algaves/pybox3d.git"
```

Next, read [Quickstart](quickstart.md) or go straight to the
[Tutorials](../tutorials/index.md).
