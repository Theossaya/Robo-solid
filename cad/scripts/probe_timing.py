"""Time NewDocument vs equation-file linking."""
import time

from swlib import EQUATIONS, PART_TEMPLATE, connect, get0

sw = connect()
t = time.time()
doc = sw.NewDocument(str(PART_TEMPLATE), 0, 0, 0)
print(f"NewDocument {time.time() - t:.1f}s", flush=True)
eq = get0(doc, "GetEquationMgr")
t = time.time(); eq.FilePath = str(EQUATIONS); print(f"FilePath {time.time() - t:.1f}s", flush=True)
t = time.time(); eq.LinkToFile = True; print(f"LinkToFile {time.time() - t:.1f}s", flush=True)
t = time.time(); get0(eq, "UpdateValuesFromExternalEquationFile"); print(f"Update {time.time() - t:.1f}s", flush=True)
print("count", get0(eq, "GetCount"), "lines in file", len(EQUATIONS.read_text().splitlines()))
t = time.time(); sw.CloseDoc(get0(doc, "GetTitle")); print(f"close {time.time() - t:.1f}s")
