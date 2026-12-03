"""The lint rule: ruff F (pyflakes) over every Python file of this repository, deps/ excluded
(each submodule is linted in its own repository), in `just check`, which CI runs in scensim's
image (its ruff, pinned there). The submodule paths are read from .gitmodules where the check
runs, so a new submodule cannot slip in or out of the list. Pure: reads files, runs nothing."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def recipe(name):
    m = re.search(rf"^{name}:.*\n((?:    .*\n|\n)+)", (ROOT / "justfile").read_text(), re.M)
    assert m, name
    return m.group(1)


def test_just_check_runs_ruff_f_over_the_repository():
    body = recipe("check")
    assert "git config -f .gitmodules --get-regexp '^submodule\\..*\\.path$'" in body
    assert 'ruff check --isolated --select F --extend-exclude "$subs" .' in body


def test_ci_runs_just_check_and_this_test():
    ci = (ROOT / ".github/workflows/ci.yml").read_text()
    assert "          just check\n" in ci
    assert "scripts/test_lint_rule.py" in recipe("test")
