#!/usr/bin/env python3
"""Screenshot of every X window of the MATLAB processes (xwd -> PNG). Usage: soak_shot.py OUTDIR TAG PID [PID ...]"""
import re, struct, subprocess, sys, os
from PIL import Image

out, tag, pids = sys.argv[1], sys.argv[2], set(sys.argv[3:])
tree = subprocess.run(["xwininfo", "-root", "-tree"], capture_output=True, text=True).stdout
n = 0
for m in re.finditer(r"^\s+(0x[0-9a-f]+) (\"[^\"]*\"|\(has no name\)).*?\s(\d+)x(\d+)\+", tree, re.M):
    wid, w, h = m.group(1), int(m.group(3)), int(m.group(4))
    if w < 100 or h < 60:
        continue
    pid = re.search(r"_NET_WM_PID\(CARDINAL\) = (\d+)", subprocess.run(["xprop", "-id", wid, "_NET_WM_PID"], capture_output=True, text=True).stdout)
    if "ANY" not in pids and (not pid or pid.group(1) not in pids):
        continue
    raw = subprocess.run(["xwd", "-silent", "-id", wid], capture_output=True).stdout
    if len(raw) < 100:
        continue
    hdr = struct.unpack(">25I", raw[:100])
    hsize, width, height, bpp, bpl, ncol = hdr[0], hdr[4], hdr[5], hdr[11], hdr[12], hdr[19]
    data = raw[hsize + ncol * 12:]
    img = Image.frombuffer("RGBX" if bpp == 32 else "RGB", (width, height), data, "raw", "BGRX" if bpp == 32 else "BGR", bpl, 1).convert("RGB")
    n += 1
    img.save(os.path.join(out, f"{tag}_{n}_{wid}.png"))
print(f"{n} window(s) saved")
