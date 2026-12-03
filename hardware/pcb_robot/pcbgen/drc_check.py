"""Fill the zones of a saved board and write KiCad's DRC report.

Run as a separate process (WriteDRCReport needs a board loaded from file):
    python3 drc_check.py board.kicad_pcb report.txt
Prints the counts of real violations (library-table warnings are ignored).
"""

import re
import sys
from collections import Counter

import pcbnew

IGNORED = {'lib_footprint_issues', 'lib_footprint_mismatch'}

b = pcbnew.LoadBoard(sys.argv[1])
pcbnew.ZONE_FILLER(b).Fill(b.Zones())
pcbnew.SaveBoard(sys.argv[1], b)
pcbnew.WriteDRCReport(b, sys.argv[2], pcbnew.EDA_UNITS_MILLIMETRES, True)
txt = open(sys.argv[2]).read()
kinds = Counter(k for k in re.findall(r'^\[(\w+)\]', txt, re.M) if k not in IGNORED)
unconn = re.search(r'Found (\d+) unconnected', txt)
print('violations:', dict(kinds), 'unconnected:', unconn.group(1) if unconn else '?')
