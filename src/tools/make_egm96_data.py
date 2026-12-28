#!/usr/bin/env python3
"""Makes gnss/egm96_data.cpp: the EGM96 geoid's height above the WGS84 ellipsoid
on a 30 minute grid, for heights above mean sea level (NMEA's altitude).

The source is NGA's EGM96 15 minute grid as GeographicLib distributes it,
egm96-15.pgm (geoids-distrib/egm96-15.tar.bz2 on the GeographicLib project's
SourceForge files; "Geoid file in PGM format", 3 mm units). Every other point
is kept: interpolated with cubic convolution (gnss/geoid.cpp) the 30 minute
grid is within 0.075 m rms and 1 m at most of the 15 minute grid's points
(the steepest mountains), and the file is a quarter the size.

usage: make_egm96_data.py egm96-15.pgm OUT.cpp
"""
import sys

def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    offset = scale = None
    fields = []
    pos = 0
    while len(fields) < 3:
        end = data.index(b'\n', pos)
        line = data[pos:end]
        pos = end + 1
        if line.startswith(b'#'):
            words = line.split()
            if len(words) == 3 and words[1] == b'Offset':
                offset = float(words[2])
            if len(words) == 3 and words[1] == b'Scale':
                scale = float(words[2])
            continue
        fields.append(line)
    if fields[0] != b'P5' or offset is None or scale is None:
        sys.exit('%s is not a GeographicLib geoid PGM' % path)
    w, h = map(int, fields[1].split())
    if (w, h) != (1440, 721):
        sys.exit('%s is %dx%d, not the 15 minute grid (1440x721)' % (path, w, h))
    raw = data[pos:pos + 2 * w * h]
    if len(raw) != 2 * w * h:
        sys.exit('%s is short' % path)
    # rows from 90N down to 90S, columns from 0E eastward, big-endian
    return [[offset + scale * ((raw[2 * (r * w + c)] << 8) | raw[2 * (r * w + c) + 1])
             for c in range(w)] for r in range(h)]

def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    g = read_pgm(sys.argv[1])
    rows = [[round(100 * g[r][c]) for c in range(0, 1440, 2)] for r in range(0, 721, 2)]
    with open(sys.argv[2], 'w') as f:
        f.write('//Made by tools/make_egm96_data.py: do not edit.\n')
        f.write('//The EGM96 geoid\'s height above the WGS84 ellipsoid (cm) every 30 minutes: rows\n')
        f.write('//from 90N to 90S, columns from 0E eastward. From NGA\'s 15 minute grid, as\n')
        f.write('//GeographicLib distributes it (egm96-15.pgm), every other point\n\n')
        f.write('namespace gnss {\n\n')
        f.write('extern const short EGM96_CM[361][720]={\n')
        for i, row in enumerate(rows):
            f.write('{' + ','.join(str(v) for v in row) + '}' + (',' if i + 1 < len(rows) else '') + '\n')
        f.write('};\n\n}\n')

if __name__ == '__main__':
    main()
