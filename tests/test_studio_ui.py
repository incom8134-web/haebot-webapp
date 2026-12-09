"""Data & Training (the Studio page): record, train and files stay; the engineer panels and lidar setup do not."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def test_studio_has_no_engineer_panels():
    html = (ROOT / "web/studio.html").read_text()
    js = (ROOT / "web/studio.js").read_text()
    i18n = (ROOT / "web/i18n.js").read_text()
    for gone in ("sec-tools", "sec-info", "guard-profile", "sv-scan", "wz-steps", "id=\"info\""):
        assert gone not in html
    assert "renderTools" not in js and "renderInfo" not in js and "guard_profile" not in js
    # Record, train and download are still on the page. Lidar setup moved to Robot setup.
    for kept in ('id="stepper"', 'id="tsect"', 'id="files"', 'id="fm-models"',
                 'id="c-go"', 'id="t-manual"', 'id="offer"'):
        assert kept in html
    assert 'id="lidar"' not in html and "renderLidar" not in js
    setup = (ROOT / "web/setup.html").read_text()
    assert 'id="lidar"' in setup and 'id="ls-start"' in setup
    assert "function renderLidar" in (ROOT / "web/setup.js").read_text()
    assert 't("fm.dlmodel")' in js
    for gone in ("studio.tools", "studio.info", "eng.servo", "inf.server", "base.profile", "sv.vel"):
        assert f'"{gone}":' not in i18n
    assert "Engineer tools and technical values" not in i18n
    assert "The same PIN opens the engineer tools." not in i18n
    assert "both PINs" not in html
    # The server still says this; the page only translates it.
    assert "Unlock the engineer tools first." in i18n
