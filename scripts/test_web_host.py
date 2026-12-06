"""The play_launch web UIs bind loopback unless SCENSIM_WEB_HOST opens them (scensim #179):
every --web-addr in the recipes and the run scripts takes its host from that host setting,
default 127.0.0.1, and none names every interface."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
FILES = [ROOT / "justfile", *sorted((ROOT / "third_party" / "autoware").glob("run-*.sh"))]
WANT = "--web-addr ${SCENSIM_WEB_HOST:-127.0.0.1}:"


def web_addrs():
    for f in FILES:
        for n, line in enumerate(f.read_text().splitlines(), 1):
            if "--web-addr" in line and not line.lstrip().startswith("#"):
                yield f.relative_to(ROOT), n, line


def test_there_are_web_uis():
    assert len(list(web_addrs())) >= 6


def test_every_web_ui_is_loopback_unless_opened():
    bad = [f"{f}:{n}: {line.strip()}" for f, n, line in web_addrs() if WANT not in line]
    assert not bad, "\n".join(bad)


def test_no_web_ui_on_every_interface():
    bad = [f"{f}:{n}" for f, n, line in web_addrs() if re.search(r"--web-addr\s+(0\.0\.0\.0|\*|\[::\])", line)]
    assert not bad, bad
