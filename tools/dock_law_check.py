"""Offline check of the opennav_docking (Jazzy 1.3.13) backward approach on a unicycle (D-065): dock pose yaw 0 vs pi."""
import math

KPHI, KDELTA, BETA, LAM = 3.0, 2.0, 0.4, 2.0
VMIN, VMAX, WMAX, SLOW = 0.08, 0.15, 0.75, 0.25
norm = lambda a: math.atan2(math.sin(a), math.cos(a))


def law(tx, ty, tyaw, backward):
    """target in robot frame (robot at origin, yaw 0)"""
    los = math.atan2(-ty, tx) + (math.pi if backward else 0.0)
    r = math.hypot(tx, ty)
    phi, delta = norm(tyaw + los), norm(0.0 + los)
    k = -(1 / r) * (KDELTA * (delta - math.atan(-KPHI * phi)) + (1 + KPHI / (1 + (KPHI * phi) ** 2)) * math.sin(delta))
    if backward:
        k = -k
    v = VMAX / (1 + BETA * abs(k) ** LAM)
    v = min(VMAX * r / SLOW, v)
    v = min(max(v, VMIN), VMAX)
    if backward:
        v = -v
    w = k * v
    wb = min(max(w, -WMAX), WMAX)
    if k != 0:
        v = wb / k
    return v, wb


def run(flip_target, x0=0.7, y0=0.03, th0=-0.06, dock=(0.0, 0.0, 0.0), proj=0.25, backward=True, T=60):
    x, y, th = x0, y0, th0
    dx_, dy_, dyaw = dock
    gx, gy = dx_ + math.cos(dyaw) * proj, dy_ + math.sin(dyaw) * proj
    dt = 0.02
    first = None
    for i in range(int(T / dt)):
        # target in base frame
        ex, ey = gx - x, gy - y
        tx, ty = math.cos(-th) * ex - math.sin(-th) * ey, math.sin(-th) * ex + math.cos(-th) * ey
        tyaw = norm(dyaw - th + (math.pi if flip_target else 0.0))
        v, w = law(tx, ty, tyaw, backward)
        if first is None:
            first = (round(v, 3), round(w, 3))
        x += v * math.cos(th) * dt; y += v * math.sin(th) * dt; th += w * dt
        if math.hypot(x - dx_, y - dy_) < 0.05:
            return f"docked at t={i*dt:.1f}s err_yaw={math.degrees(norm(th-dyaw)):.1f} first cmd {first}"
    return f"NOT docked: end ({x:.2f},{y:.2f},{math.degrees(th):.0f}deg) first cmd {first}"


for flip in (True, False):
    print(f"flip_target={flip}: {run(flip)}")
    print(f"   offset start y=-0.10: {run(flip, y0=-0.10, th0=0.1)}")

print("dock yaw = pi (pose points from staging into the dock):")
for y0, th0 in ((0.03, -0.06), (-0.10, 0.10), (0.15, -0.15), (0.0, 0.0)):
    print(f"  start y={y0:+.2f} yaw={th0:+.2f}: {run(True, y0=y0, th0=th0, dock=(0.0, 0.0, math.pi))}")
