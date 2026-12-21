#!/usr/bin/env python3
"""Bring up the LT7683 + LMT035QV015U panel through the bridge firmware."""
import sys, time, argparse
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from bridge import Bridge

W, H = 320, 240
# panel typ (SYNC-DE mode): HBP 43, HFP 8, HPW 4, VBP 12, VFP 8, VPW 4
TIMING = dict(hbp=43, hfp=8, hpw=8, vbp=12, vfp=8, vpw=4)

def pll_spec(xi, target_mhz, od_code, r):
    """N for FOUT = xi*N/R/OD with OD from datasheet table {0:1,1:2,2:2,3:4}."""
    od = {0: 1, 1: 2, 2: 2, 3: 4}[od_code]
    n = round(target_mhz * r * od / xi)
    return (n, r, od_code), xi * n / r / od

def bringup(b, pclk=6.0, od=3, r=6, cclk=100, mclk=100, colorbar=False, verbose=True):
    log = print if verbose else (lambda *a, **k: None)
    log("reset:", b.lt_hard_reset())
    log("status after reset: %02X" % b.status())
    ok = b.check_system_ok()
    log("system ok:", ok, "REG01=%02X" % b.rr(0x01))
    b.soft_reset()
    xi = 12.0
    p, pf = pll_spec(xi, pclk, od, r)
    m, mf = pll_spec(xi, mclk, 2, 6)
    c, cf = pll_spec(xi, cclk, 2, 6)
    log(f"PLL: pclk N/R/OD={p} -> {pf:.2f} MHz ; mclk {m} -> {mf:.1f} ; cclk {c} -> {cf:.1f}")
    b.pll(xi, p, m, c)
    log("REG00=%02X REG01=%02X" % (b.rr(0x00), b.rr(0x01)))
    b.sdram_init()
    log("sdram ready, status %02X" % b.status())
    # REG01: 24-bit TFT output (bits4:3=00), 8-bit host bus for now (bit0=0), keypad off
    r1 = b.rr(0x01) & ~0x18 & ~0x20
    b.wr(0x01, r1)
    # REG02: 16bpp direct write, L->R T->B
    b.wr(0x02, (b.rr(0x02) & ~0x80 & ~0x06) | 0x40)
    # REG03: graphic mode, SDRAM destination
    b.wr(0x03, b.rr(0x03) & ~0x07)
    # REG12: scan L->R, T->B, RGB order, pclk falling(bit7=1 per Levetop), display off for now
    r12 = 0x80 | (0x20 if colorbar else 0)
    b.wr(0x12, r12)
    # REG13: HSYNC low, VSYNC low, DE high active; idle states default
    b.wr(0x13, 0x03)
    b.panel_timing(W, H, **TIMING)
    # REG10: main window 16bpp, sync mode
    b.wr(0x10, (b.rr(0x10) & ~0x0D) | 0x04)
    # REG5E: canvas block mode, 16bpp
    b.wr(0x5E, (b.rr(0x5E) & ~0x07) | 0x01)
    b.window_setup(W, H)
    # display on
    b.wr(0x12, r12 | 0x40)
    log("display on; REG12=%02X REG13=%02X" % (b.rr(0x12), b.rr(0x13)))
    return b

def backlight(b, on=True):
    # PWM0 pin -> V_DISP_EN (TPS61040 EN). Use it as GPIO-C7 output.
    b.wr(0x85, b.rr(0x85) & ~0x03)          # PWM0 pin = GPIO-C7
    b.wr(0xF3, b.rr(0xF3) & ~0x80)          # GPIOC7 output
    v = b.rr(0xF4)
    b.wr(0xF4, (v | 0x80) if on else (v & ~0x80))
    # PWM1 -> dimming network: drive PWM timer1 output low (duty 0) => max brightness
    b.wr(0x85, (b.rr(0x85) & ~0x0C) | 0x08)  # PWM1 = timer1 output
    b.wr(0x8C, 0); b.wr(0x8D, 0)             # compare = 0
    b.wr(0x8E, 0xFF); b.wr(0x8F, 0x00)       # count
    b.wr(0x86, (b.rr(0x86) & ~0x70) | 0x30)  # timer1 reload + start, no invert

def measure_frame_rate(b, ms=2000):
    # enable VSYNC time-base interrupt on INT#, count falling edges
    b.wr(0x0C, 0xFF)              # clear flags
    b.wr(0x0B, 0x10)              # enable VSYNC interrupt
    b.wr(0x0D, 0x00)              # unmask
    r = b.cmd(f"intcount {ms}", timeout=ms / 1000 + 5)
    b.wr(0x0B, 0x00)
    return r

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--pclk", type=float, default=6.0)
    ap.add_argument("--od", type=int, default=3)
    ap.add_argument("--r", type=int, default=6)
    ap.add_argument("--colorbar", action="store_true")
    ap.add_argument("--nobl", action="store_true")
    a = ap.parse_args()
    b = Bridge()
    bringup(b, pclk=a.pclk, od=a.od, r=a.r, colorbar=a.colorbar)
    if not a.nobl:
        backlight(b, True)
    print("frame rate:", measure_frame_rate(b))
    print("status %02X" % b.status())
