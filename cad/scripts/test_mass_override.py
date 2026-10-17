"""Probe: envelope mass via generated custom material. Closes without saving."""
from swlib import Part, connect, get0

sw = connect()
p = Part(sw, "probe_mass")
p.block("Top Plane", 0, 0, 0.15, 0.23, 0.085)
m = p.envelope_mass(2.68)
print("envelope mass", round(m, 4), "target 2.68")
sw.CloseDoc(get0(p.doc, "GetTitle"))
