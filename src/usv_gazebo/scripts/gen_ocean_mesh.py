#!/usr/bin/env python3
"""Generate the ocean surface mesh (Wavefront OBJ).

Uniform 2 m grid inside +/-INNER metres (where waves are displaced by the vertex shader),
then geometrically growing cells out to +/-OUTER metres so a single seamless mesh reaches
the horizon.
"""
import sys

INNER = 200.0
STEP = 2.0
GROWTH = 1.16
OUTER = 12000.0


def axis():
    n = int(round(INNER / STEP))
    pts = [i * STEP for i in range(-n, n + 1)]
    outer = []
    x, d = INNER, STEP
    while x < OUTER:
        d *= GROWTH
        x = min(x + d, OUTER)
        outer.append(x)
    return [-v for v in reversed(outer)] + pts + outer


def main(path):
    a = axis()
    n = len(a)
    with open(path, 'w') as f:
        f.write('# USV ocean grid %dx%d\no ocean\n' % (n, n))
        for y in a:
            f.write(''.join('v %.2f %.2f 0\n' % (x, y) for x in a))
        f.write('vn 0 0 1\n')
        for j in range(n - 1):
            rows = []
            for i in range(n - 1):
                v0 = j * n + i + 1
                v1 = v0 + 1
                v2 = v0 + n
                v3 = v2 + 1
                rows.append('f %d//1 %d//1 %d//1\nf %d//1 %d//1 %d//1\n' % (v0, v1, v3, v0, v3, v2))
            f.write(''.join(rows))


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'ocean_grid.obj')
