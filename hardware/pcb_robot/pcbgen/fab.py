"""JLCPCB assembly files: BOM (Comment, Designator, Footprint, LCSC) and CPL."""

import csv
import os
from collections import OrderedDict

import pcbnew

import controller as C

SERVO_CONN = ('5267-03A compatible 2.5 mm 3P (A2501WV-3P)', 'C48579978')


def bom_cpl(board, out_dir, name='base'):
    rows = OrderedDict()
    cpl = []
    parts = {ref: (p[2], p[1], p[3]) for ref, p in C.PARTS.items()}
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        if ref in parts:
            value, foot, lcsc = parts[ref]
        elif ref.startswith('J') and fp.GetValue().startswith('5267'):
            value, foot, lcsc = SERVO_CONN[0], 'Molex_SPOX_5267-03A_Vertical', SERVO_CONN[1]
        else:
            continue
        key = (value, foot, lcsc)
        rows.setdefault(key, []).append(ref)
        pos = fp.GetPosition()
        cpl.append([ref, '%.3f' % pcbnew.ToMM(pos.x), '%.3f' % (-pcbnew.ToMM(pos.y)),
                    'Bottom' if fp.IsFlipped() else 'Top', '%.1f' % (fp.GetOrientationDegrees() % 360)])
    with open(os.path.join(out_dir, f'{name}_BOM_JLCPCB.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Comment', 'Designator', 'Footprint', 'LCSC Part #', 'Quantity'])
        for (value, foot, lcsc), refs in rows.items():
            refs = sorted(refs, key=lambda r: (r.rstrip('0123456789'), int(''.join(c for c in r if c.isdigit()) or 0)))
            w.writerow([value, ','.join(refs), foot, lcsc, len(refs)])
    with open(os.path.join(out_dir, f'{name}_CPL_JLCPCB.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'])
        for r in sorted(cpl):
            w.writerow(r)
    return rows
