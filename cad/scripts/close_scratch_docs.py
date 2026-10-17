"""Close unsaved scratch documents left by aborted scripts (never-saved PartN/AssemN), except `keep`."""
import sys

from swlib import connect, get0

keep = set(sys.argv[1:]) or {"Part1"}
sw = connect()
doc = get0(sw, "GetFirstDocument")
titles = []
while doc is not None:
    titles.append((get0(doc, "GetTitle"), get0(doc, "GetPathName")))
    doc = get0(doc, "GetNext")
for title, path in titles:
    base = title.split(".")[0].rstrip(" *")
    if not path and base not in keep and base.startswith(("Part", "Assem")):
        sw.CloseDoc(title)
        print("closed", title)
    else:
        print("kept", title, path or "(unsaved)")
