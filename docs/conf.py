"""Sphinx configuration for pybox3d documentation."""

import re
from pathlib import Path

_pyproject = Path(__file__).resolve().parent.parent / "pyproject.toml"
_version_match = re.search(r'^version\s*=\s*"([^"]+)"', _pyproject.read_text(encoding="utf-8"), re.M)

project = "pybox3d"
author = "Algaves"
copyright = "2026, Algaves"
release = _version_match.group(1) if _version_match else "2026c0"
version = release

extensions = [
    "myst_parser",
]

myst_enable_extensions = [
    "colon_fence",
    "deflist",
    "tasklist",
]
myst_heading_anchors = 3

source_suffix = {
    ".md": "markdown",
}

exclude_patterns = [
    "_build",
    "Thumbs.db",
    ".DS_Store",
    "superpowers",
]

html_theme = "sphinx_rtd_theme"
html_favicon = "images/favicon.svg"
html_theme_options = {
    "navigation_depth": 4,
    "collapse_navigation": False,
    "titles_only": False,
}
