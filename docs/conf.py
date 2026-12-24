# Configuration file for the Sphinx documentation builder.
#
# The English and the Chinese documentation are two independent source trees:
# docs/en and docs/zh. Both trees use this file. Select the Chinese settings
# with the Sphinx tag "zh":
#
#   sphinx-build -c docs docs/en docs/build/html/en
#   sphinx-build -c docs -t zh docs/zh docs/build/html/zh
#
# docs/build_docs.py runs both builds and writes the files of the site root.
#
# For the full list of built-in configuration values, see the documentation:
# https://www.sphinx-doc.org/en/master/usage/configuration.html

import json
import os
import sys
from importlib.metadata import version as package_version
from pathlib import Path

# Make docstring_parser.py importable.
sys.path.insert(0, str(Path(__file__).parent))

# Sphinx puts the "tags" object into the namespace of this file.
docs_language = "zh" if tags.has("zh") else "en"  # noqa: F821

# -- Project information -----------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#project-information

project = "Bones"
copyright = "2026, The Bones authors"
author = "The Bones authors"
# The version has one source: pyproject.toml. Install the package to read it.
release = package_version("robot-bones")
version = release
language = "zh_CN" if docs_language == "zh" else "en"

# -- General configuration ---------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#general-configuration

extensions = [
    "autodoc2",
    "myst_parser",
    "sphinx_copybutton",
    "sphinx.ext.napoleon",
]

templates_path = ["_templates"]
exclude_patterns = []

# Options for autodoc2 extension. The path is relative to the source tree.
autodoc2_packages = [
    "../../src/robot_bones",
]
autodoc2_module_all_regexes = []
# Modules that are not part of the Python interface: the command line, the web server, and the file that runs
# inside Fusion.
autodoc2_skip_module_regexes = [
    r"robot_bones\.__main__",
    r"robot_bones\.cli",
    r"robot_bones\.server",
    r"robot_bones\.static_site",
    r"robot_bones\.scene",
    r"robot_bones\.fusion\.builder",
]
# Do not show names that start with an underscore.
autodoc2_hidden_objects = ["inherited", "private"]

# autodoc2_render_plugin = "myst"
autodoc2_docstring_parser_regexes = [
    # this will render all docstrings as Markdown
    (r".*", "docstring_parser"),
]
## ignore all warnings from this package
# nitpick_ignore_regex = [
#     ("py:.*", r"robot_bones\..*"),
# ]

# myst config
## enable md docstring
myst_enable_extensions = [
    "colon_fence",
    "fieldlist",
]


# -- Options for HTML output -------------------------------------------------
# https://www.sphinx-doc.org/en/master/usage/configuration.html#options-for-html-output

html_theme = "furo"

# The deployment workflows set DOCS_BASE_URL to the public address of the site.
site_base_url = os.environ.get("DOCS_BASE_URL", "").rstrip("/")
if site_base_url:
    html_baseurl = f"{site_base_url}/{docs_language}/"

# The language link in the sidebar. See _templates/sidebar/language.html.
html_context = {
    "other_language": "en" if docs_language == "zh" else "zh",
    "other_language_name": "English" if docs_language == "zh" else "中文",
}
# tools/build_site.py sets DOCS_PREVIEW_IMAGE to the address of the card that link previews show, with {language}
# where the language goes. Every page then carries the tags for link previews. See _templates/page.html.
if os.environ.get("DOCS_PREVIEW_IMAGE"):
    html_context["preview_image"] = os.environ["DOCS_PREVIEW_IMAGE"].replace("{language}", docs_language)
    html_context["preview_locale"] = "zh_CN" if docs_language == "zh" else "en_US"
# tools/build_site.py sets DOCS_IN_SITE: the documentation is then one part of the project site, two folders below
# its root, and the sidebar links to the homepage, the builder and the motor page. See _templates/sidebar/site.html.
if os.environ.get("DOCS_IN_SITE"):
    html_context["site_links"] = [
        ("主页" if docs_language == "zh" else "Home", "zh/index.html" if docs_language == "zh" else "index.html"),
        ("Builder", f"builder/index.html?lang={docs_language}"),
        ("电机库" if docs_language == "zh" else "Actuators", f"builder/motors.html?lang={docs_language}"),
    ]
html_sidebars = {
    "**": [
        "sidebar/brand.html",
        "sidebar/site.html",
        "sidebar/language.html",
        "sidebar/search.html",
        "sidebar/scroll-start.html",
        "sidebar/navigation.html",
        "sidebar/ethical-ads.html",
        "sidebar/scroll-end.html",
        "sidebar/variant-selector.html",
    ]
}

# The logo files and the colours are in docs/design. tokens.json is the one source of the colours.
html_static_path = ["design/icons"]
html_favicon = "design/icons/bones-favicon.png"
design_colors = json.loads((Path(__file__).parent / "design" / "tokens.json").read_text(encoding="utf-8"))["color"]

# Options for Furo theme. The brand colour is the project's green: the darker one on light pages, the lighter one on
# dark pages (contrast 5.2:1 and 8.7:1 against the page). The wordmark holds the name, so the sidebar hides its own.
html_theme_options = {
    "light_logo": "bones-wordmark-light.svg",
    "dark_logo": "bones-wordmark-dark.svg",
    "sidebar_hide_name": True,
    "light_css_variables": {
        "color-brand-primary": design_colors["signal"]["oklch"],
        "color-brand-content": design_colors["signal"]["oklch"],
    },
    "dark_css_variables": {
        "color-brand-primary": design_colors["spark"]["oklch"],
        "color-brand-content": design_colors["spark"]["oklch"],
    },
}
# The "view" and "edit" buttons need the address of the repository. GitHub Actions gives it in GITHUB_REPOSITORY
# ("owner/name"); a local build has no buttons.
github_repository = os.environ.get("GITHUB_REPOSITORY", "")
if github_repository:
    html_theme_options.update(
        {
            "source_repository": f"https://github.com/{github_repository}",
            "source_branch": "main",
            "source_directory": f"docs/{docs_language}/",
            "top_of_page_buttons": ["view", "edit"],
        }
    )
