"""Time LinkToFile for subsets of equations.txt to find the slow line(s) or scaling."""
import sys
import tempfile
import time
from pathlib import Path

from swlib import EQUATIONS, PART_TEMPLATE, connect, get0

lines = EQUATIONS.read_text().splitlines()
sw = connect()


def time_link(subset, tag):
    tmp = Path(tempfile.gettempdir()) / f"eq_{tag}.txt"
    tmp.write_text("\n".join(subset) + "\n")
    doc = sw.NewDocument(str(PART_TEMPLATE), 0, 0, 0)
    eq = get0(doc, "GetEquationMgr")
    eq.FilePath = str(tmp)
    t = time.time()
    eq.LinkToFile = True
    dt = time.time() - t
    sw.CloseDoc(get0(doc, "GetTitle"))
    print(f"{tag:>14s}: {len(subset):3d} lines -> {dt:6.1f}s", flush=True)
    return dt


for n in [int(a) for a in sys.argv[1:]] or [20, 40, 60, 80]:
    time_link(lines[:n], f"first{n}")
