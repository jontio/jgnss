#!/usr/bin/env python3
"""Makes gnss/nequick_data.cpp: the ITU-R (CCIR) foF2 and M(3000)F2 coefficient
maps for each month and the MODIP grid that NeQuick G uses, as given in Annex C of
the Galileo "Ionospheric Correction Algorithm for Galileo Single Frequency Users"
(Issue 1.2, 2016) and distributed with the JRC NeQuick G implementation.

usage: make_nequick_data.py CCIR_FOLDER MODIP_FILE OUT.cpp
  CCIR_FOLDER has ccir11 .. ccir22 (.asc or .txt), 2858 numbers each
  MODIP_FILE is the wrapped 39x39 MODIP grid (modipNeQG_wrapped.asc / modip2001_wrapped.asc)
"""
import os, re, sys

def numbers(path):
    with open(path) as f:
        return re.findall(r'[-+]?\d*\.?\d+(?:[eEdD][-+]?\d+)?', f.read())

def main():
    if len(sys.argv) != 4:
        sys.exit(__doc__)
    ccir_dir, modip_file, out = sys.argv[1:]
    months = []
    for m in range(1, 13):
        name = None
        for ext in ('.asc', '.txt'):
            p = os.path.join(ccir_dir, 'ccir%d%s' % (m + 10, ext))
            if os.path.exists(p):
                name = p
                break
        if not name:
            sys.exit('no ccir%d in %s' % (m + 10, ccir_dir))
        v = numbers(name)
        if len(v) != 2858:
            sys.exit('%s has %d numbers, not 2858' % (name, len(v)))
        months.append([x.replace('D', 'E').replace('d', 'e') for x in v])
    modip = numbers(modip_file)
    if len(modip) != 39 * 39:
        sys.exit('%s has %d numbers, not 1521' % (modip_file, len(modip)))
    with open(out, 'w') as f:
        f.write('//Made by tools/make_nequick_data.py: do not edit.\n')
        f.write('//ITU-R (CCIR) maps of the coefficients of foF2 (2x76x13) and M(3000)F2 (2x49x9)\n')
        f.write('//for low (R12=0) and high (R12=100) solar activity, one set a month (ccir11..ccir22\n')
        f.write('//for January..December), and the MODIP grid (39x39, wrapped), as in Annex C of the\n')
        f.write('//Galileo Ionospheric Correction Algorithm for Galileo Single Frequency Users (2016)\n\n')
        f.write('namespace gnss {\n\n')
        f.write('extern const double NEQUICK_CCIR[12][2858]={\n')
        for m, v in enumerate(months):
            f.write('{//ccir%d\n' % (m + 11))
            for i in range(0, len(v), 6):
                f.write(','.join(v[i:i + 6]) + (',\n' if i + 6 < len(v) else '\n'))
            f.write('}' + (',\n' if m < 11 else '\n'))
        f.write('};\n\n')
        f.write('extern const double NEQUICK_MODIP[39][39]={\n')
        for r in range(39):
            f.write('{' + ','.join(modip[r * 39:(r + 1) * 39]) + '}' + (',\n' if r < 38 else '\n'))
        f.write('};\n\n}\n')

main()
