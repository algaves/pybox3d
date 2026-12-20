# Working on the documentation

The documentation lives in `docs/` and is built with
[Sphinx](https://www.sphinx-doc.org/),
[MyST-Parser](https://myst-parser.readthedocs.io/), and
[sphinx-rtd-theme](https://sphinx-rtd-theme.readthedocs.io/). The `docs`
dependency group installs all three:

```sh
uv sync --group docs
uv run sphinx-autobuild docs docs/_build/html        # live-reloading preview at http://127.0.0.1:8000
uv run sphinx-build -W -b html docs docs/_build/html # strict static build
```

The `-W` flag turns warnings into errors and catches broken links, missing
pages, and malformed directives. Run it before pushing docs changes, then
remove `docs/_build/` if you do not need the rendered HTML.

## Keeping the API reference in sync

`src/pybox3d/_pybox3d.pyi` is hand-maintained and describes the compiled
extension's public API. Keep the pages under `docs/reference/` aligned with it
and with `src/pybox3d/_ext/*.c`:

- `docs/reference/modules/`: module-level symbols (`__version__`,
  `BOX_KIND_*` constants, `VecLike` / `QuatLike` aliases, and the
  `Box3DError` / `CapacityError` exceptions).
- `docs/reference/classes/`: one page per public type (constructor and
  attributes).
- `docs/reference/functions/`: one page per type's methods.

When you change an attribute, method, constant, or type alias, update both the
stub and its matching reference page.
