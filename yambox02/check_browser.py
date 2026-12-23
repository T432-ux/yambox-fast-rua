"""Exercise the workbench without touching the robot, using a test or saved RGB-D packet."""

from __future__ import annotations

import argparse
from pathlib import Path
import re
import tempfile

from playwright.sync_api import expect, sync_playwright

from .bridge import unpack
from .observe import decode
from .station import ROLES
from .test_observation import FixtureFeed, offline_server, sample


def verify(packet, channel):
    info, _ = unpack(packet)
    ident = info["calibration"]
    _, frames = decode(packet, ident)
    if len(frames) != 3 or not all(f.z16 is not None for f in frames.values()):
        raise ValueError("Use a complete RGB-D packet")
    feed = FixtureFeed(packet)
    feed.ident = ident
    with offline_server(feed) as server, sync_playwright() as tools:
        base = f"http://127.0.0.1:{server.server_port}"
        browser = tools.chromium.launch(channel=channel, headless=True)
        page = browser.new_page(viewport={"width": 1280, "height": 720})
        errors = []
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.on(
            "request",
            lambda r: (
                errors.append("External request")
                if not r.url.startswith((base, "blob:", "data:"))
                else None
            ),
        )
        page.goto(base + "/#real")
        loc = page.locator
        expect(loc("#yam-metrics")).to_contain_text("深度 3/3")
        expect(loc(".yam-card canvas:visible")).to_have_count(6)
        expect(loc("#prompt")).to_be_hidden()
        loc("#yam-bright").click()
        expect(loc("#yam-bright")).to_have_attribute("aria-pressed", "true")
        loc("#yam-hold").click()
        expect(loc("#yam-status")).to_contain_text("已定格")
        with tempfile.TemporaryDirectory() as tmp:
            with page.expect_download() as dl:
                loc("#yam-save").click()
            dest = Path(tmp) / "saved.rgbd"
            dl.value.save_as(dest)
            assert dest.read_bytes() == packet, "freeze must preserve original packet bytes"
        count = feed.calls
        checked = valid = 0
        for role in ROLES:
            card = loc(f'[data-cam="{role}"]')
            for kind, x, y in [
                ("rgb", 0.34, 0.75),
                ("depth", 0.67, 0.75),
                ("rgb", 0.02, 0.02),
                ("depth", 0.5, 0.5),
            ]:
                box = card.locator(f".yam-{kind} canvas").bounding_box()
                px, py = int(box["x"] + x * box["width"]), int(box["y"] + y * box["height"])
                page.mouse.click(px, py)
                u = int((px - box["x"]) * 640 / box["width"])
                v = int((py - box["y"]) * 480 / box["height"])
                z = frames[role].at(u, v)
                text = loc("#yam-point").inner_text()
                assert f"({u}, {v})" in text, (text, u, v)
                if z is None:
                    assert "无有效深度" in text
                else:
                    val = float(re.search(r"([0-9.]+) mm", text)[1])
                    assert abs(z * 1000 - val) < 0.05001, (text, z)
                    assert ("超出理想范围" in text) == (val < 70 or val > 500)
                    valid += 1
                for other in ("rgb", "depth"):
                    rgb = card.locator(f".yam-{other} canvas").bounding_box()
                    marker = card.locator(f".yam-{other} .yam-cross").bounding_box()
                    assert abs(marker["x"] + 10 - rgb["x"] - (u + 0.5) / 640 * rgb["width"]) < 1
                    assert abs(marker["y"] + 10 - rgb["y"] - (v + 0.5) / 480 * rgb["height"]) < 1
                checked += 1
        assert feed.calls == count and valid > 0
        loc(".yam-expand").first.click()
        expect(loc(".yam-card:visible")).to_have_count(1)
        page.keyboard.press("Escape")
        expect(loc(".yam-card:visible")).to_have_count(3)
        for mode, expected in (("rgb", 3), ("depth", 3), ("both", 6)):
            loc(f'[data-view="{mode}"]').click()
            expect(loc(".yam-card canvas:visible")).to_have_count(expected)
        for w, h in [
            (1920, 1080),
            (1440, 900),
            (1280, 720),
            (1024, 760),
            (768, 900),
            (390, 850),
            (320, 800),
        ]:
            page.set_viewport_size({"width": w, "height": h})
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth + 1"), w
        page.set_viewport_size({"width": 1280, "height": 720})
        loc("#yam-clear").click()
        expect(loc(".yam-cross:visible")).to_have_count(0)
        loc("#yam-connect").click()
        expect(loc(".yam-card canvas:visible")).to_have_count(0)
        feed.packet = sample(
            preview=True, change=lambda m: m.update(calibration=ident, time_ns=1000)
        )
        loc("#yam-connect").click()
        expect(loc("#yam-status")).to_contain_text("现场遥操作")
        expect(loc(".yam-card canvas:visible")).to_have_count(3)
        feed.packet = sample(
            missing="left", change=lambda m: m.update(calibration=ident, time_ns=2000)
        )
        expect(loc("#yam-status")).to_contain_text("缺帧")
        expect(loc(".yam-card canvas:visible")).to_have_count(4)
        feed.packet = packet
        expect(loc(".yam-card canvas:visible")).to_have_count(6)
        loc("#lang").click()
        expect(loc("#yam-metrics")).to_contain_text("Depth 3/3")
        loc('#mainnav a[href="#home"]').click()
        expect(loc("#prompt")).to_be_visible()
        browser.close()
        assert not errors, errors
        print(
            f"PASS · {checked} points ({valid} measured, {checked - valid} holes), marker alignment, "
            "exact packet, disconnect, RGB fallback, dropped view, recovery, EN, 7 widths"
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--channel", default="chrome")
    parser.add_argument("--packet", type=Path)
    args = parser.parse_args()
    verify(args.packet.read_bytes() if args.packet else sample(), args.channel)
