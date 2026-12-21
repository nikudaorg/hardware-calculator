#!/usr/bin/env python3
"""Example calculator UI rendered with LT7683 primitives via the bridge."""
import sys; from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge import Bridge

rgb = Bridge.rgb
BG, BAR, PANEL = rgb(12, 16, 28), rgb(20, 60, 80), rgb(24, 30, 48)
WHITE, GRAY, DIM = rgb(240, 240, 240), rgb(150, 160, 175), rgb(90, 100, 120)
ACCENT, GREEN, AMBER = rgb(0, 220, 200), rgb(80, 220, 120), rgb(255, 180, 40)

def draw(b):
    b.fill_rect(0, 0, 319, 239, BG)
    # status bar
    b.fill_rect(0, 0, 319, 21, BAR)
    b.text(6, 3, "CALC AI", WHITE, size=16)
    b.text(150, 3, "DEG", ACCENT, size=16)
    b.text(196, 3, "USB", GRAY, size=16)
    # battery glyph
    b.rect(272, 5, 306, 16, WHITE); b.fill_rect(307, 8, 310, 13, WHITE)
    b.fill_rect(274, 7, 296, 14, GREEN)
    b.text(240, 3, "73%", GRAY, size=16)
    # history
    b.text(10, 30, "2+2", DIM, size=16);            b.text(230, 30, "= 4", GRAY, size=16)
    b.text(10, 48, "sqrt(2)", DIM, size=16);        b.text(150, 48, "= 1.41421356", GRAY, size=16)
    b.line(10, 68, 309, 68, DIM)
    # current expression + result
    b.text(10, 78, "12*(3+4.5)", WHITE, size=24)
    b.text(10, 108, "= 90", ACCENT, size=32, sx=2, sy=2)
    # AI hint bubble
    b.round_rect(10, 170, 309, 204, 6, 6, PANEL)
    b.round_rect(10, 170, 309, 204, 6, 6, ACCENT, fill=False)
    b.circle(26, 187, 8, AMBER)
    b.text(42, 173, "AI: 12*(3+4.5) = 12*7.5", WHITE, size=16)
    b.text(42, 188, "tip: press = again for frac", GRAY, size=16)
    # soft keys
    labels = ["HIST", "AI", "MODE", "MENU"]
    for i, lab in enumerate(labels):
        x0 = 6 + i * 78; x1 = x0 + 72
        b.round_rect(x0, 212, x1, 236, 5, 5, BAR if i != 1 else ACCENT)
        b.text(x0 + (72 - 8 * len(lab)) // 2, 216, lab, WHITE if i != 1 else BG, size=16)

if __name__ == "__main__":
    b = Bridge()
    draw(b)
    print("UI drawn, status %02X" % b.status())
