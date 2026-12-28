#!/usr/bin/env python3
"""Makes src/gnss/gps_l1c_tables.cpp, GPS and QZSS L1C's code tables, from
IS-GPS-800J (doc/IS-GPS-800J.pdf):

    python3 src/tools/make_l1c_tables.py doc/IS-GPS-800J.pdf > src/gnss/gps_l1c_tables.cpp

It needs pdftotext (poppler-utils). From the ICD's text it takes:
  Table 6.2-1        the Legendre sequence of length 10223 (octal)
  Tables 3.2-2, 6.3-1 each PRN's (1..210) Weil and insertion indices of
                     L1CP and L1CD, with their first and last 24 chips (octal)
  Tables 3.2-3, 6.3-2 each PRN's overlay code: S1's polynomial, S1's (and for
                     PRNs 64..210 S2's) initial condition, and its first and
                     last 11 bits (octal)
  Tables 6.2-2..6.2-13 the LDPC codes of subframes 2 and 3: H = [A B T; C D E]
and checks them: every code it makes from them must start and end with the
chips the ICD prints, the Legendre sequence must be the quadratic residues of
10223, each LDPC submatrix's rows and columns must have the ones Tables
6.2-14..6.2-17 say, T must be lower triangular, and the ICD's encoder must
make codewords. It stops with an error if anything is missing or wrong.
"""
import re
import subprocess
import sys


def text_of(path):
    if path.endswith('.txt'):
        return open(path, errors='replace').read()
    return subprocess.run(['pdftotext', '-layout', path, '-'], capture_output=True, text=True, check=True).stdout


def body_line(lines, pattern, after=0):
    """the first line from after matching pattern that isn't in the table of
    contents (no dot leaders)"""
    r = re.compile(pattern)
    for i in range(after, len(lines)):
        if r.search(lines[i]) and '....' not in lines[i]:
            return i
    raise SystemExit('not found: ' + pattern)


def octal_bits(digits, nbits):
    """an octal string as bits, MSB first, keeping the last nbits (the ICD's
    octal values have a leading 0 bit dropped)"""
    bits = ''.join(format(int(d, 8), '03b') for d in digits)
    return [int(b) for b in bits[len(bits) - nbits:]]


def main():
    lines = text_of(sys.argv[1]).split('\n')

    # ---- the Legendre sequence: 426 groups of 8 octal digits, 10224 bits
    # with a first 0 bit to drop
    a = body_line(lines, r'Table 6\.2-1\. Legendre Sequence \(Octal\)')
    b = body_line(lines, r'^\s*NOTE:\s+The above sequence', a)
    groups = []
    for line in lines[a + 1:b]:
        if re.fullmatch(r'\s*([0-7]{8}\s*)+', line):
            groups += line.split()
    legendre_octal = ''.join(groups)
    if len(legendre_octal) != 3408:
        raise SystemExit('Legendre: %d octal digits, not 3408' % len(legendre_octal))
    L = octal_bits(legendre_octal, 10223)
    residues = [0] * 10223
    for k in range(1, 10223):
        residues[(k * k) % 10223] = 1
    if L != residues:
        raise SystemExit('Legendre: Table 6.2-1 is not the quadratic residues of 10223')

    # ---- ranging codes
    row9 = re.compile(r'^\s*(\d{1,3})\**\s+(\d+)\s+(\d+)\s+([0-7]{8})\s+([0-7]{8})\s+(\d+)\s+(\d+)\s+([0-7]{8})\s+([0-7]{8})\s*$')
    # (the rows are in PRN order, so a row's PRN is its place: pdftotext
    # sometimes drops a digit of the PRN column, e.g. 38 as 3. Each row's own
    # numbers are checked by the chips the ICD prints for it, below. PRNs
    # 173..202 have a * after them: codes suited to a BOC(1,1) pilot)
    def numbered(rows, first, what):
        out = {}
        for k, (label, data) in enumerate(rows):
            prn = first + k
            if label != prn:
                sys.stderr.write('%s: the row after PRN %d reads as PRN %d; taken as %d\n' % (what, prn - 1, label, prn))
            out[prn] = data
        return out

    codes = {}
    for start, end, first in ((r'Table 3\.2-2\.\s+L1C Ranging Codes Parameter Assignments \(sheet 1 of 3\)', r'Table 3\.2-3\.\s+L1CO Overlay Code Parameter Assignments \(sheet 1 of 3\)', 1),
                              (r'Table 6\.3-1\.\s+Additional L1C Ranging Codes Parameter Assignments \(sheet 1 of 7\)', r'^\s*6\.3\.1\.2 Additional L1C Overlay Code Sequences', 64)):
        a = body_line(lines, start)
        b = body_line(lines, end, a)
        rows = []
        for line in lines[a:b]:
            m = row9.match(line)
            if m:
                rows.append((int(m.group(1)), (int(m.group(2)), int(m.group(3)), m.group(4), m.group(5), int(m.group(6)), int(m.group(7)), m.group(8), m.group(9))))
        codes.update(numbered(rows, first, 'ranging codes'))
    if sorted(codes) != list(range(1, 211)):
        raise SystemExit('ranging codes: missing PRNs %s' % sorted(set(range(1, 211)) - set(codes)))

    expansion = [0, 1, 1, 0, 1, 0, 0]

    def ranging_code(w, p):
        weil = [L[t] ^ L[(t + w) % 10223] for t in range(10223)]
        return weil[:p - 1] + expansion + weil[p - 1:]

    def octal_of(bits):
        return ''.join(str(4 * bits[i] + 2 * bits[i + 1] + bits[i + 2]) for i in range(0, len(bits), 3))

    for prn, (wp, pp, fp, lp, wd, pd, fd, ld) in codes.items():
        for w, p, first, last, name in ((wp, pp, fp, lp, 'L1CP'), (wd, pd, fd, ld, 'L1CD')):
            c = ranging_code(w, p)
            if len(c) != 10230 or octal_of(c[:24]) != first or octal_of(c[-24:]) != last:
                raise SystemExit('%s PRN %d: made %s ... %s, the ICD has %s ... %s' % (name, prn, octal_of(c[:24]), octal_of(c[-24:]), first, last))

    # ---- overlay codes
    row4 = re.compile(r'^\s*(\d{1,2})\**\s+([0-7]{4})\s+([0-7]{4})\s+([0-7]{4})\s*$')
    row6 = re.compile(r'^\s*(\d{2,3})\**\s+([0-7]{4})\s+([0-7]{4})\s+([0-7]{4})\s+([0-7]{4})\s+([0-7]{4})\s*$')
    overlays = {}
    a = body_line(lines, r'Table 3\.2-3\.\s+L1CO Overlay Code Parameter Assignments \(sheet 1 of 3\)')
    b = body_line(lines, r'^\s*3\.2\.2\.2 Non-Standard Codes', a)
    rows = []
    for line in lines[a:b]:
        m = row4.match(line)
        if m:
            # (PRNs 1..63: S1 only, its initial condition is the first 11 bits)
            rows.append((int(m.group(1)), (m.group(2), m.group(3), '0000', m.group(3), m.group(4))))
    overlays.update(numbered(rows, 1, 'overlays'))
    a = body_line(lines, r'Table 6\.3-2\.\s+Additional L1CO Overlay Code Parameter Assignments \(sheet 1 of 7\)')
    b = body_line(lines, r'^\s*6\.3\.2 Pre-Operational Use', a)
    rows = []
    for line in lines[a:b]:
        m = row6.match(line)
        if m:
            rows.append((int(m.group(1)), (m.group(2), m.group(3), m.group(4), m.group(5), m.group(6))))
    overlays.update(numbered(rows, 64, 'overlays'))
    if sorted(overlays) != list(range(1, 211)):
        raise SystemExit('overlays: missing PRNs %s' % sorted(set(range(1, 211)) - set(overlays)))

    def lfsr(poly, init, n):
        """the 11-stage generator of Figure 3.2-2: the register n11..n1 is the
        initial condition and its first 11 outputs (n11 first); each shift
        puts n11 out and the polynomial's sum in at n1"""
        m = octal_bits(poly, 12)  # 1, m10, ..., m1, 1 (x^11 first)
        reg = octal_bits(init, 11)  # n11..n1
        out = []
        for _ in range(n):
            out.append(reg[0])
            # x^11 is the output (n11); taps m_j at n_(11-j)... the feedback
            # into n1 is the sum of the stages the polynomial's terms pick
            fb = reg[0]
            for j in range(1, 11):
                if m[11 - j]:
                    fb ^= reg[11 - j]
            reg = reg[1:] + [fb]
        return out

    s2_poly = '5001'  # 1 + x^9 + x^11, PRNs 64..210 (6.3.1.2)
    for prn, (poly, s1i, s2i, first, last) in overlays.items():
        s = lfsr(poly, s1i, 1800)
        if prn >= 64:
            s = [x ^ y for x, y in zip(s, lfsr(s2_poly, s2i, 1800))]
        if octal_of([0] + s[:11]) != first or octal_of([0] + s[-11:]) != last:
            raise SystemExit('L1CO PRN %d: made %s ... %s, the ICD has %s ... %s' % (prn, octal_of([0] + s[:11]), octal_of([0] + s[-11:]), first, last))

    # ---- the LDPC codes' parity check matrices: H = [A B T; C D E], a gap
    # of 1 (Figure 3.2-5), from Tables 6.2-2..6.2-13 (the coordinates of the
    # ones, 1 based, a note under each sheet giving the submatrix's size)
    pair = re.compile(r'(\d+)\s*,\s*(\d+)')
    note = re.compile(r'Coordinates of elements with value .1. in submatrix ([ABCDET]) \((\d+) rows?, (\d+) columns?\)')

    def submatrix(sf, name):
        # (a table's later sheets have no stop after its number)
        title = re.compile(r'Table 6\.2-\d+\.?\s+LDPC Submatrix %s for Subframe %d' % (name, sf))
        ones, dims, inside = [], None, False
        for line in lines:
            if '....' in line:
                continue
            if title.search(line):
                inside = True
                continue
            if inside:
                m = note.search(line)
                if m:
                    d = (int(m.group(2)), int(m.group(3)))
                    if m.group(1) != name or (dims and dims != d):
                        raise SystemExit('LDPC subframe %d %s: a sheet\'s note says %s %s' % (sf, name, m.group(1), d))
                    dims, inside = d, False
                    continue
                ones += [(int(r), int(c)) for r, c in pair.findall(line)]
        if dims is None or not ones:
            raise SystemExit('LDPC subframe %d %s: not found' % (sf, name))
        if len(set(ones)) != len(ones):
            raise SystemExit('LDPC subframe %d %s: a one twice' % (sf, name))
        if any(not (1 <= r <= dims[0] and 1 <= c <= dims[1]) for r, c in ones):
            raise SystemExit('LDPC subframe %d %s: a one outside its %d x %d' % (sf, name, dims[0], dims[1]))
        return dims, set(ones)

    words = {'one': 1, 'two': 2, 'three': 3, 'four': 4, 'five': 5, 'six': 6, 'seven': 7}

    def weight_table(number):
        """Tables 6.2-14..17: the ones in some rows and columns (the rest as
        the notes say): {row: n}, {column: n}, row default, column default"""
        a = body_line(lines, r'Table %s\.\s+Number of 1.s in LDPC Submatrix' % number)
        hdr = next(i for i in range(a, a + 8) if re.search(r'\bColumn\b', lines[i]))
        split = lines[hdr].index('Column') - 4
        rows, cols = {}, {}
        i = hdr + 2  # (after the 'No. 1's' line)
        while not lines[i].lstrip().startswith('*'):
            # (a column range, "x through y n" or "x & y n", is the line's
            # last four words; other column entries are well right of the
            # rows' under the Column heading)
            tok = [(t.start(), t.group()) for t in re.finditer(r'\S+', lines[i])]
            w = [v for _, v in tok]
            if 'through' in w or '&' in w:
                j = w.index('through') if 'through' in w else w.index('&')
                left, right = w[:j - 1], w[j - 1:]
            else:
                left = [v for p, v in tok if p < split]
                right = [v for p, v in tok if p >= split]
            nums = [int(v) for v in left]
            if len(nums) % 2:
                raise SystemExit('Table %s: a row entry "%s"' % (number, lines[i].strip()))
            for k in range(0, len(nums), 2):
                rows[nums[k]] = nums[k + 1]
            if right:
                if 'through' in right or '&' in right:
                    x, y, n = int(right[0]), int(right[2]), int(right[3])
                    for c in (range(x, y + 1) if 'through' in right else (x, y)):
                        cols[c] = n
                else:
                    v = [int(t) for t in right]
                    if len(v) % 2:
                        raise SystemExit('Table %s: a column entry "%s"' % (number, lines[i].strip()))
                    for k in range(0, len(v), 2):
                        cols[v[k]] = v[k + 1]
            i += 1
        notes = ' '.join(lines[i:i + 6])
        rd = re.search(r'Row numbers not identified in this table have (\w+) 1', notes)
        cd = re.search(r'Column numbers not identified in this table have (\w+) 1', notes)
        return rows, cols, words[rd.group(1)], (words[cd.group(1)] if cd else None)

    ldpc = {}
    for sf, wa, wt in ((2, '6.2-14', '6.2-15'), (3, '6.2-16', '6.2-17')):
        (ma, k), A = submatrix(sf, 'A')
        (mb, g), B = submatrix(sf, 'B')
        (mt, nt), T = submatrix(sf, 'T')
        (gc, kc), C = submatrix(sf, 'C')
        (gd, gd2), D = submatrix(sf, 'D')
        (ge, ne), E = submatrix(sf, 'E')
        m, n = ma + g, k + ma + g
        if not (g == 1 and mb == mt == nt == ne == ma and gc == gd == gd2 == ge == g and kc == k and n == 2 * k):
            raise SystemExit('LDPC subframe %d: the submatrices\' sizes don\'t fit' % sf)
        if any(c > r for r, c in T) or any((r, r) not in T for r in range(1, mt + 1)):
            raise SystemExit('LDPC subframe %d: T isn\'t lower triangular with ones on its diagonal' % sf)
        for number, X, nrows, ncols in ((wa, A, ma, k), (wt, T, mt, mt)):
            rows, cols, rdef, cdef = weight_table(number)
            for r in range(1, nrows + 1):
                have = sum(1 for (rr, _) in X if rr == r)
                if have != rows.get(r, rdef):
                    raise SystemExit('LDPC subframe %d: row %d has %d ones, Table %s says %d' % (sf, r, have, number, rows.get(r, rdef)))
            for c in range(1, ncols + 1):
                want = cols.get(c, cdef)
                have = sum(1 for (_, cc) in X if cc == c)
                if want is None or have != want:
                    raise SystemExit('LDPC subframe %d: column %d has %d ones, Table %s says %s' % (sf, c, have, number, want))
        # H, 0 based: rows 0..m-2 are [A B T], row m-1 is [C D E]
        H = sorted([(r - 1, c - 1) for r, c in A] + [(r - 1, k + c - 1) for r, c in B] + [(r - 1, k + g + c - 1) for r, c in T] +
                   [(m - g + r - 1, c - 1) for r, c in C] + [(m - g + r - 1, k + c - 1) for r, c in D] + [(m - g + r - 1, k + g + c - 1) for r, c in E])
        # the ICD's encoder (3.2.3.4) on random messages: H times each codeword
        # (s, p1, p2) must be 0
        import random
        rnd = random.Random(sf)
        rows_of = [[] for _ in range(m)]
        for r, c in H:
            rows_of[r].append(c)

        def tinv(x):  # T^-1 x: T lower triangular, ones on its diagonal
            y = [0] * mt
            for r in range(mt):
                v = x[r]
                for c in rows_of[r]:
                    j = c - (k + g)
                    if 0 <= j < r:
                        v ^= y[j]
                y[r] = v
            return y

        def mul(X, x, nrows):  # X x (X's ones 1 based in itself)
            y = [0] * nrows
            for r, c in X:
                y[r - 1] ^= x[c - 1]
            return y

        phi = (sum(tinv([1 if (r, 1) in B else 0 for r in range(1, mt + 1)])[c - 1] for (_, c) in E) + len(D)) % 2
        if phi != 1:
            raise SystemExit('LDPC subframe %d: phi = E T^-1 B + D is %d' % (sf, phi))
        for _ in range(20):
            s = [rnd.randint(0, 1) for _ in range(k)]
            As = mul(A, s, ma)
            Cs = mul(C, s, g)
            ETAs = sum(tinv(As)[c - 1] for (_, c) in E) % 2
            p1 = [(ETAs + Cs[0]) % 2]
            Bp1 = [p1[0] if (r, 1) in B else 0 for r in range(1, mt + 1)]
            p2 = tinv([(a + b) % 2 for a, b in zip(As, Bp1)])
            cw = s + p1 + p2
            if any(sum(cw[c] for c in rows_of[r]) % 2 for r in range(m)):
                raise SystemExit('LDPC subframe %d: an encoded message isn\'t a codeword' % sf)
        ldpc[sf] = (m, n, k, g, H)

    # ---- the source
    out = sys.stdout
    out.write('//made by src/tools/make_l1c_tables.py from IS-GPS-800J (01-AUG-2022): don\'t edit\n')
    out.write('//(its tables 6.2-1, 3.2-2, 6.3-1, 3.2-3 and 6.3-2: every code made from them\n')
    out.write('//starts and ends as the ICD prints, which the script and gnss_tests check;\n')
    out.write('//and 6.2-2..6.2-13, the LDPC codes, checked against 6.2-14..6.2-17)\n')
    out.write('#include "gps_l1c_tables.h"\n\nnamespace gnss {\nnamespace l1c_tables {\n\n')
    out.write('const char *const legendre_octal=\n')
    for i in range(0, len(legendre_octal), 96):
        out.write('    "%s"\n' % legendre_octal[i:i + 96])
    out.write('    ;\n\n')
    out.write('const Code codes[210]={\n')
    for prn in range(1, 211):
        wp, pp, fp, lp, wd, pd, fd, ld = codes[prn]
        out.write('    {%d,%d,0%s,0%s,%d,%d,0%s,0%s},//%d\n' % (wp, pp, fp, lp, wd, pd, fd, ld, prn))
    out.write('};\n\n')
    out.write('const Overlay overlays[210]={\n')
    for prn in range(1, 211):
        poly, s1i, s2i, first, last = overlays[prn]
        out.write('    {0%s,0%s,0%s,0%s,0%s},//%d\n' % (poly, s1i, s2i, first, last, prn))
    out.write('};\n\n')
    for sf in (2, 3):
        m, n, k, g, H = ldpc[sf]
        out.write('//subframe %d: H (%d x %d), its ones as (row, column) 0 based, row by row\n' % (sf, m, n))
        out.write('static const unsigned short ldpc_sf%d_ones[%d][2]={\n' % (sf, len(H)))
        for i in range(0, len(H), 10):
            out.write('    ' + ','.join('{%d,%d}' % rc for rc in H[i:i + 10]) + ',\n')
        out.write('};\n')
        out.write('const Ldpc ldpc_sf%d={%d,%d,%d,%d,ldpc_sf%d_ones,%d};\n\n' % (sf, m, n, k, g, sf, len(H)))
    out.write('}\n}\n')


if __name__ == '__main__':
    main()
