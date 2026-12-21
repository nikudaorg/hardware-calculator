#!/usr/bin/env python3
"""Host side of the bridge firmware protocol + LT7683 helper layer."""
import sys, time, glob, serial

def find_port():
    ports = glob.glob("/dev/cu.usbmodem*")
    return ports[0] if ports else None

class Bridge:
    def __init__(self, port=None, timeout=5):
        port = port or find_port()
        if not port:
            raise RuntimeError("no /dev/cu.usbmodem* port")
        self.s = serial.Serial(port, 115200, timeout=timeout, write_timeout=2)
        time.sleep(0.05)
        self.s.reset_input_buffer()
        r = self.cmd("ping")
        if not r.startswith("OK bridge"):
            raise RuntimeError(f"unexpected ping reply: {r!r}")

    def cmd(self, line, timeout=None):
        if timeout is not None:
            self.s.timeout = timeout
        self.s.write((line + "\n").encode())
        r = self.s.readline().decode(errors="replace").strip()
        if r.startswith("ERR"):
            raise RuntimeError(f"{line!r} -> {r}")
        return r

    def lines(self, line, n):
        self.s.write((line + "\n").encode())
        return [self.s.readline().decode(errors="replace").rstrip() for _ in range(n)]

    # ---- LT7683 primitives ----
    def status(self):        return int(self.cmd("st"), 16)
    def wc(self, reg):       self.cmd(f"wc {reg:02X}")
    def wd(self, *vals):     self.cmd("wd " + " ".join(f"{v:04X}" for v in vals))
    def rd(self, n=1):       return [int(x, 16) for x in self.cmd(f"rd {n}").split()]
    def wr(self, reg, val):  self.cmd(f"wr {reg:02X} {val & 0xFF:02X}")
    def rr(self, *regs):
        v = [int(x, 16) for x in self.cmd("rr " + " ".join(f"{r:02X}" for r in regs)).split()]
        return v[0] if len(regs) == 1 else v
    def set_bits(self, reg, mask):   self.wr(reg, self.rr(reg) | mask)
    def clr_bits(self, reg, mask):   self.wr(reg, self.rr(reg) & ~mask & 0xFF)
    def dump(self):
        return self.lines("dump", 16)
    def wait_busy(self, mask=0x08, timeout=2.0):
        t = time.time()
        while self.status() & mask:
            if time.time() - t > timeout:
                raise TimeoutError(f"LT busy (status={self.status():02X})")

    # ---- LT7683 init (adapted from Levetop LT768_Lib) ----
    def lt_hard_reset(self):
        return self.cmd("lt reset")

    def check_system_ok(self, tries=50):
        for _ in range(tries):
            st = self.status()
            if (st & 0x02) == 0:
                time.sleep(0.001)
                if self.rr(0x01) & 0x80:
                    return True
                self.wr(0x01, 0x80)
            time.sleep(0.005)
        return False

    def soft_reset(self):
        self.wr(0x00, self.rr(0x00) | 0x01)
        for _ in range(100):
            if not (self.rr(0x00) & 0x01):
                return
            time.sleep(0.001)

    def pll(self, xi_mhz, pclk, mclk, cclk):
        """Program the three PLLs. Each spec is (N, R, OD_code)."""
        def reg(spec):
            n, r, od = spec
            return ((od & 3) << 6) | ((r & 0x1F) << 1) | ((n >> 8) & 1), n & 0xFF
        for base, spec in ((0x05, pclk), (0x07, mclk), (0x09, cclk)):
            c1, c2 = reg(spec)
            self.wr(base, c1); self.wr(base + 1, c2)
        # reconfigure PLL and wait for ready
        self.wr(0x00, 0x80)
        for _ in range(100):
            if self.rr(0x01) & 0x80:
                break
            time.sleep(0.001)

    def sdram_init(self):
        for r, v in ((0xE0, 0x29), (0xE1, 0x03), (0xE2, 0x1A), (0xE3, 0x06), (0xE4, 0x01)):
            self.wr(r, v)
        t = time.time()
        while not (self.status() & 0x04):
            if time.time() - t > 1.0:
                raise TimeoutError(f"SDRAM not ready, status={self.status():02X}")

    def panel_timing(self, w, h, hbp, hfp, hpw, vbp, vfp, vpw):
        self.wr(0x14, (w // 8) - 1);  self.wr(0x15, w % 8)
        self.wr(0x1A, (h - 1) & 0xFF); self.wr(0x1B, (h - 1) >> 8)
        self.wr(0x16, max(hbp // 8 - 1, 0) if hbp >= 8 else 0); self.wr(0x17, hbp % 8 if hbp >= 8 else hbp)
        self.wr(0x18, max(hfp // 8 - 1, 0)); self.wr(0x19, max(hpw // 8 - 1, 0))
        self.wr(0x1C, (vbp - 1) & 0xFF); self.wr(0x1D, (vbp - 1) >> 8)
        self.wr(0x1E, vfp - 1); self.wr(0x1F, vpw - 1)

    def window_setup(self, w, h, addr=0):
        # main image
        for i, r in enumerate((0x20, 0x21, 0x22, 0x23)): self.wr(r, (addr >> (8 * i)) & 0xFF)
        self.wr(0x24, w & 0xFF); self.wr(0x25, w >> 8)
        for r in (0x26, 0x27, 0x28, 0x29): self.wr(r, 0)
        # canvas
        for i, r in enumerate((0x50, 0x51, 0x52, 0x53)): self.wr(r, (addr >> (8 * i)) & 0xFF)
        self.wr(0x54, w & 0xFF); self.wr(0x55, w >> 8)
        # active window
        for r in (0x56, 0x57, 0x58, 0x59): self.wr(r, 0)
        self.wr(0x5A, w & 0xFF); self.wr(0x5B, w >> 8); self.wr(0x5C, h & 0xFF); self.wr(0x5D, h >> 8)

    # ---- drawing ----
    def fg_color(self, rgb565):
        self.wr(0xD2, (rgb565 >> 8) & 0xF8); self.wr(0xD3, (rgb565 >> 3) & 0xFC); self.wr(0xD4, (rgb565 << 3) & 0xF8)

    def fill_rect(self, x0, y0, x1, y1, color):
        self.fg_color(color)
        for r, v in ((0x68, x0), (0x69, x0 >> 8), (0x6A, y0), (0x6B, y0 >> 8), (0x6C, x1), (0x6D, x1 >> 8), (0x6E, y1), (0x6F, y1 >> 8)):
            self.wr(r, v & 0xFF)
        self.wr(0x76, 0xE0)
        self.wait_busy()

    def line(self, x0, y0, x1, y1, color):
        self.fg_color(color)
        for r, v in ((0x68, x0), (0x69, x0 >> 8), (0x6A, y0), (0x6B, y0 >> 8), (0x6C, x1), (0x6D, x1 >> 8), (0x6E, y1), (0x6F, y1 >> 8)):
            self.wr(r, v & 0xFF)
        self.wr(0x67, 0x80)
        self.wait_busy()

if __name__ == "__main__":
    b = Bridge()
    for a in sys.argv[1:]:
        print(b.cmd(a))


# ---- text (internal CGROM fonts: 8x16, 12x24, 16x32) ----
def _rgb565(r, g, b):
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)

class BridgeText:
    """Mixin-style helpers bound onto Bridge."""

def bg_color(self, rgb565):
    self.wr(0xD5, (rgb565 >> 8) & 0xF8); self.wr(0xD6, (rgb565 >> 3) & 0xFC); self.wr(0xD7, (rgb565 << 3) & 0xF8)

def text(self, x, y, s, color=0xFFFF, bg=None, size=16, sx=1, sy=1, spacing=0):
    """Draw ASCII text with the internal font. bg=None -> transparent background."""
    self.wait_busy()
    self.fg_color(color)
    if bg is not None:
        bg_color(self, bg)
    cc = self.rr(0xCC) & ~0xF0                       # internal CGROM, clear size bits
    cc |= {16: 0x00, 24: 0x10, 32: 0x20}[size]
    self.wr(0xCC, cc)
    cd = 0x00                                        # no alignment, 0 deg
    if bg is None: cd |= 0x40                        # transparent background
    cd |= ((sx - 1) & 3) << 2 | ((sy - 1) & 3)
    self.wr(0xCD, cd)
    self.wr(0xD0, spacing & 0x1F)                    # char-to-char spacing (line distance reg holds both in Levetop lib)
    for r, v in ((0x63, x), (0x64, x >> 8), (0x65, y), (0x66, y >> 8)): self.wr(r, v & 0xFF)
    self.wr(0x03, self.rr(0x03) | 0x04)              # text mode
    self.wc(0x04)
    data = s.encode("latin-1", "replace")
    for i in range(0, len(data), 32):
        self.wd(*data[i:i + 32])
    self.wait_busy(0x08, 2.0)
    self.wr(0x03, self.rr(0x03) & ~0x04)             # back to graphic mode

def rect(self, x0, y0, x1, y1, color):
    self.fg_color(color)
    for r, v in ((0x68, x0), (0x69, x0 >> 8), (0x6A, y0), (0x6B, y0 >> 8), (0x6C, x1), (0x6D, x1 >> 8), (0x6E, y1), (0x6F, y1 >> 8)):
        self.wr(r, v & 0xFF)
    self.wr(0x76, 0xA0)
    self.wait_busy()

def round_rect(self, x0, y0, x1, y1, rx, ry, color, fill=True):
    self.fg_color(color)
    for r, v in ((0x68, x0), (0x69, x0 >> 8), (0x6A, y0), (0x6B, y0 >> 8), (0x6C, x1), (0x6D, x1 >> 8), (0x6E, y1), (0x6F, y1 >> 8),
                 (0x77, rx), (0x78, rx >> 8), (0x79, ry), (0x7A, ry >> 8)):
        self.wr(r, v & 0xFF)
    self.wr(0x76, 0xF0 if fill else 0xB0)
    self.wait_busy()

def circle(self, cx, cy, r, color, fill=True):
    self.fg_color(color)
    for reg, v in ((0x7B, cx), (0x7C, cx >> 8), (0x7D, cy), (0x7E, cy >> 8), (0x77, r), (0x78, r >> 8), (0x79, r), (0x7A, r >> 8)):
        self.wr(reg, v & 0xFF)
    self.wr(0x76, 0xC0 if fill else 0x80)
    self.wait_busy()

Bridge.bg_color = bg_color
Bridge.text = text
Bridge.rect = rect
Bridge.round_rect = round_rect
Bridge.circle = circle
Bridge.rgb = staticmethod(_rgb565)
