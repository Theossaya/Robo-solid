#!/usr/bin/env python3
"""Fault test helper (Stage 7): spawn a static box at world 'x,y[,sx,sy]' (default 0.6 x 0.6 m, 0.6 m tall) so the
station there is unreachable. The fault mission uses a full-width barrier across the IP-02 corridor (D-099)."""
import subprocess
import sys


def main():
    v = [float(s) for s in sys.argv[1].split(",")]
    x, y = v[0], v[1]
    sx, sy = (v[2], v[3]) if len(v) >= 4 else (0.6, 0.6)
    size = f"{sx} {sy} 0.6"
    sdf = ("<sdf version='1.9'><model name='fault_blocker'><static>true</static><link name='l'>"
           f"<collision name='c'><geometry><box><size>{size}</size></box></geometry></collision>"
           f"<visual name='v'><geometry><box><size>{size}</size></box></geometry>"
           "<material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material></visual></link></model></sdf>")
    req = f'sdf: "{sdf}" pose: {{position: {{x: {x}, y: {y}, z: 0.3}}}} name: "fault_blocker"'
    r = subprocess.run(["gz", "service", "-s", "/world/industrial_plant/create", "--reqtype", "gz.msgs.EntityFactory",
                        "--reptype", "gz.msgs.Boolean", "--timeout", "5000", "--req", req], capture_output=True, text=True)
    print(f"fault blocker {sx} x {sy} m at ({x}, {y}): {'spawned' if 'true' in r.stdout else 'FAILED ' + r.stdout + r.stderr}",
          flush=True)


if __name__ == "__main__":
    main()
