"""The documentation: the two languages have the same pages and the same code, and the examples run."""

import re
from pathlib import Path

import pytest
import yaml

from robot_bones import Design

DOCS_DIR = Path(__file__).resolve().parents[1] / "docs"

# An example line that needs something a test run does not have: a file from Fusion, Isaac Lab, a browser, or the
# reader's own robot file.
NOT_RUN = ("asimpledog_fusion.json", "isaaclab_assets", "articulation_cfg", ".view(", "robots/my_robot.yaml")


def pages(language: str) -> list[str]:
    """Return the Markdown pages of one language, without the generated API pages."""
    root = DOCS_DIR / language
    files = (file.relative_to(root) for file in root.rglob("*.md"))
    return sorted(file.as_posix() for file in files if file.parts[0] != "apidocs")


def blocks(language: str, page: str, kind: str = "python") -> list[str]:
    """Return the fenced code blocks of one kind on a page."""
    text = (DOCS_DIR / language / page).read_text(encoding="utf-8")
    return re.findall(rf"```{kind}\n(.*?)```", text, re.DOTALL)


def without_comments(block: str) -> str:
    lines = (line.split("  #")[0].rstrip() for line in block.splitlines() if not line.lstrip().startswith("#"))
    return "\n".join(lines)


def test_languages_have_the_same_pages():
    assert pages("en") == pages("zh")
    assert "index.md" in pages("en")


@pytest.mark.parametrize("page", pages("en"))
def test_languages_have_the_same_code(page):
    for kind in ("python", "yaml"):
        english = [without_comments(block) for block in blocks("en", page, kind)]
        chinese = [without_comments(block) for block in blocks("zh", page, kind)]
        assert english == chinese, f"{page}: the {kind} examples differ between docs/en and docs/zh"


@pytest.mark.parametrize("page", [page for page in pages("en") if blocks("en", page)])
def test_python_examples_run(page, tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    names = {"Design": Design, "design": Design.load("go2")}  # some pages start from "a design"
    for block in blocks("en", page):
        lines = [line for line in block.splitlines() if not any(mark in line for mark in NOT_RUN)]
        exec(compile("\n".join(lines), f"{page} example", "exec"), names)


def test_robot_file_and_python_example_give_the_same_robot():
    from_file = Design(yaml.safe_load(blocks("en", "user/robot-files.md", "yaml")[0]))
    names: dict = {}
    exec(blocks("en", "user/robot-files.md")[0], names)
    assert names["design"].mjcf() == from_file.mjcf()
    assert names["design"].info["ndof"] == 2
