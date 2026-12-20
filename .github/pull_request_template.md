## Description
<!-- Provide a brief summary of the changes and the rationale behind them. -->

## Related Issues & Milestone
<!-- Link to the issue(s) this PR fixes or relates to (e.g., Closes #123), and note the target milestone if applicable. -->

## Type of Change
- [ ] Bug fix (non-breaking change which fixes an issue)
- [ ] New feature (non-breaking change which adds functionality)
- [ ] Refactoring / Performance improvement
- [ ] Documentation update (docstrings, README, Sphinx)
- [ ] C-extension build / packaging / CI improvement
- [ ] Breaking change (fix or feature that would cause existing functionality to not work as expected)

## Checklist
- [ ] Linting passes: `uv run ruff check .`
- [ ] Touched files formatted: `uv run ruff format --check <files>`
- [ ] Type checking passes: `uv run mypy`
- [ ] Tests pass: `uv run pytest` (rebuilt with `uv sync --reinstall-package pybox3d` if C sources changed)
- [ ] Warning-clean C build passes (if C sources changed): `cmake -S . -B /tmp/b3build -DBOX3D_WERROR=ON && cmake --build /tmp/b3build --parallel`
- [ ] Docs build cleanly (if docs changed): `uv run sphinx-build -W -b html docs docs/_build/html`
- [ ] `CHANGELOG.md` and `docs/changelog.md` updated in sync (if applicable)
- [ ] Reference docs / `docs/limitations.md` / `docs/index.md` toctree updated (if public API or scope changed)

## Testing
<!-- Describe the tests added or run to verify your changes: -->

```sh
uv sync --reinstall-package pybox3d
uv run pytest
uv run ruff check .
uv run mypy
```

## Additional Context
<!-- Describe any alternative solutions, design decisions, or reviewer notes. -->
