## Release Summary
- **Target Version:** `YYYYx0` (e.g., `2026d0`)
- **Milestone:** <!-- Link or name of the GitHub Milestone -->
- **Release Notes Highlights:**
  <!-- Brief summary of the key changes in this release. -->

## Version Bump Checklist
- [ ] `version` updated in `pyproject.toml`
- [ ] `PYBOX3D_VERSION` updated in `src/pybox3d/_ext/module.c`
- [ ] `CHANGELOG.md` updated (`## [<version>] - YYYY-MM-DD` moved from `[Unreleased]`)
- [ ] `docs/changelog.md` updated identically (using relative Markdown links)

## Pre-Release Verification
- [ ] Clean C extension rebuild: `uv sync --reinstall-package pybox3d`
- [ ] Warning-clean C build: `cmake -S . -B /tmp/b3build -DBOX3D_WERROR=ON && cmake --build /tmp/b3build --parallel`
- [ ] Linting passes: `uv run ruff check .`
- [ ] Type checking passes: `uv run mypy`
- [ ] Full test suite passes: `uv run pytest`
- [ ] Docs build cleanly: `uv run sphinx-build -W -b html docs docs/_build/html`

## Post-Merge Steps
- [ ] Merge this PR into `main`
- [ ] Create a GitHub Release with tag `v<version>` targeting `main` (auto-generates notes via `.github/release.yml` and triggers `.github/workflows/publish.yml` to build sdist/wheels, publish to PyPI, and attach release assets)
- [ ] Close the corresponding GitHub Milestone
