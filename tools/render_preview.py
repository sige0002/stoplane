"""Render the README animation with Chromium and ffmpeg. Requires Playwright."""

from __future__ import annotations

import argparse
import subprocess
import tempfile
from pathlib import Path

from playwright.sync_api import sync_playwright
from stoplane.demo import demo


def capture(browser, source, frames):
    page = browser.new_page(viewport={"width": 1080, "height": 800})
    errors = []
    page.on("pageerror", lambda e: errors.append(e))
    page.goto(source.as_uri())
    page.wait_for_selector("canvas.scene")
    # Hold briefly on the minimum gap, then show the full detour.
    ticks = (
        [0] * 5
        + list(range(0, 42, 2))
        + [42] * 10
        + list(range(42, 96, 2))
        + list(range(96, 225, 4))
        + [240] * 10
    )
    for i, tick in enumerate(ticks):
        page.evaluate("tick=>seek(tick)", tick)
        page.screenshot(
            path=frames / f"{i:04}.png", clip={"x": 0, "y": 0, "width": 1080, "height": 756}
        )
    for width in [1080, 390]:
        page.set_viewport_size({"width": width, "height": 800})
        for i in range(4):
            page.locator("nav button").nth(i).click()
            for shape in ("caps", "mesh"):
                page.select_option("#geometry", shape)
                page.locator("#peak").click()
                if page.evaluate("document.documentElement.scrollWidth>innerWidth"):
                    raise RuntimeError(f"Overflow at {width}px")
                if i in (0, 1) and page.locator(".raw .badge").inner_text().lower() != "overlap":
                    raise RuntimeError("Expected the overlap badge")
    if errors:
        raise RuntimeError(errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--chromium")
    args = parser.parse_args()
    out = Path(__file__).resolve().parents[1] / "docs"
    demo(out / "replay.html")
    with tempfile.TemporaryDirectory() as temp:
        frames = Path(temp)
        with sync_playwright() as p:
            browser = p.chromium.launch(executable_path=args.chromium)
            capture(browser, out.joinpath("replay.html"), frames)
            browser.close()
        subprocess.run(
            [
                "ffmpeg",
                "-loglevel",
                "error",
                "-y",
                "-framerate",
                "20",
                "-i",
                str(frames / "%04d.png"),
                "-filter_complex",
                "[0:v]scale=940:-2:flags=lanczos,split[a][b];[a]palettegen=stats_mode=diff[p];[b][p]paletteuse=dither=bayer:bayer_scale=4:diff_mode=rectangle",
                "-loop",
                "0",
                str(out / "preview.gif"),
            ],
            check=True,
        )


if __name__ == "__main__":
    main()
