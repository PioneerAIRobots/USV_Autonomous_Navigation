#!/usr/bin/env python3
"""Generate the inflatable catamaran pontoon mesh (binary STL, metres, +x = bow).

Round tube of radius R with a flat transom at the stern and an ellipsoidal bow that
sweeps upward (like a WAM-V style pontoon).
"""
import math
import struct
import sys

L = 4.9          # overall length
R = 0.25         # tube radius
BOW_START = 1.25  # x where the bow taper begins
SHEER = 0.18     # how far the bow tip rises
NX = 60
NT = 36


def section(x):
    """Return (radius, centre z) of the cross-section at x."""
    xs = -L / 2
    xe = L / 2
    if x <= BOW_START:
        return R, 0.0
    s = (x - BOW_START) / (xe - BOW_START)
    r = R * math.sqrt(max(1.0 - s * s, 0.0)) if s < 1.0 else 0.0
    return max(r, 0.0), SHEER * s * s


def build():
    xs = [-L / 2 + L * i / NX for i in range(NX + 1)]
    rings = []
    for x in xs:
        r, zc = section(x)
        rings.append([(x, r * math.cos(2 * math.pi * k / NT), zc + r * math.sin(2 * math.pi * k / NT))
                      for k in range(NT)])
    tris = []
    for i in range(NX):
        a, b = rings[i], rings[i + 1]
        for k in range(NT):
            k2 = (k + 1) % NT
            tris.append((a[k], b[k2], b[k]))
            tris.append((a[k], a[k2], b[k2]))
    # Transom cap.
    c = (xs[0], 0.0, 0.0)
    ring = rings[0]
    for k in range(NT):
        tris.append((c, ring[(k + 1) % NT], ring[k]))
    return tris


def normal(t):
    (ax, ay, az), (bx, by, bz), (cx, cy, cz) = t
    ux, uy, uz = bx - ax, by - ay, bz - az
    vx, vy, vz = cx - ax, cy - ay, cz - az
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    n = math.sqrt(nx * nx + ny * ny + nz * nz) or 1.0
    return nx / n, ny / n, nz / n


def main(path):
    tris = build()
    with open(path, 'wb') as f:
        f.write(b'usv pontoon'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tris)))
        for t in tris:
            f.write(struct.pack('<3f', *normal(t)))
            for v in t:
                f.write(struct.pack('<3f', *v))
            f.write(b'\0\0')


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'pontoon.stl')
