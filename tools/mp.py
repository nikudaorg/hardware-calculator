#!/usr/bin/env python3
"""Minimal robust raw-REPL runner for MicroPython over USB CDC."""
import sys, time, serial, glob

def find_port():
    ports = glob.glob("/dev/cu.usbmodem*")
    return ports[0] if ports else None

def run(code, port=None, timeout=20, verbose=False):
    port = port or find_port()
    if not port:
        raise SystemExit("no /dev/cu.usbmodem* port")
    s = serial.Serial(port, 115200, timeout=0.2, write_timeout=2)
    try:
        s.write(b"\r\x03\x03")  # interrupt
        time.sleep(0.2); s.read(s.in_waiting or 1)
        s.write(b"\r\x01")      # raw REPL
        t0 = time.time(); buf = b""
        while b"raw REPL; CTRL-B to exit\r\n>" not in buf and time.time() - t0 < 5:
            buf += s.read(256)
        if b"raw REPL" not in buf:
            return None, f"no raw repl prompt, got: {buf!r}"
        s.write(code.encode() + b"\x04")
        t0 = time.time(); buf = b""
        while not buf.startswith(b"OK") and time.time() - t0 < 5:
            buf += s.read(2)
        out = buf[2:]
        t0 = time.time()
        while out.count(b"\x04") < 2 and time.time() - t0 < timeout:
            out += s.read(1024)
        parts = out.split(b"\x04")
        stdout = parts[0].decode(errors="replace")
        stderr = parts[1].decode(errors="replace") if len(parts) > 1 else ""
        s.write(b"\r\x02")  # back to friendly REPL
        return stdout, stderr
    finally:
        s.close()

if __name__ == "__main__":
    code = sys.stdin.read() if len(sys.argv) < 2 or sys.argv[1] == "-" else open(sys.argv[1]).read()
    out, err = run(code)
    if out is None:
        print("ERROR:", err); sys.exit(2)
    sys.stdout.write(out)
    if err.strip():
        sys.stdout.write("\n--- stderr ---\n" + err); sys.exit(1)
