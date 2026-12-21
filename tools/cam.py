#!/usr/bin/env python3
"""Grab a frame from the DroidCam feed. Usage: cam.py [out.jpg] [crop x0 y0 x1 y1]"""
import os, sys, time, urllib.request
URL = os.environ["DROIDCAM_URL"]
out = sys.argv[1] if len(sys.argv) > 1 else "/tmp/cam_now.jpg"
data = urllib.request.urlopen(URL, timeout=10).read()
open(out, "wb").write(data)
if len(sys.argv) > 6 and sys.argv[2] == "crop":
    from PIL import Image
    im = Image.open(out); box = tuple(int(v) for v in sys.argv[3:7])
    im.crop(box).resize(((box[2]-box[0])*2, (box[3]-box[1])*2)).save(out)
print(out, len(data))
