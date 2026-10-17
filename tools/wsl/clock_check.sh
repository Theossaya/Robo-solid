#!/usr/bin/env bash
# Diagnose /clock: publishers and monotonicity.
source /mnt/c/Users/Blue/Robo-solid/tools/wsl/env.sh
pkill -f "gz sim" 2>/dev/null; pkill -f "ros2 launch" 2>/dev/null; sleep 2
ros2 launch rover_bringup sim.launch.py thermal:=false cameras:=false > /tmp/clock_check.log 2>&1 &
SIM=$!
for i in $(seq 1 60); do sleep 2; ros2 control list_controllers 2>/dev/null | grep -q "diff_drive_controller.*active" && break; done
echo "== /clock publishers"; ros2 topic info /clock -v | grep -E "Node name|Publisher count|Reliability"
echo "== gz /clock publishers"; gz topic -i -t /clock 2>/dev/null | head
python3 - <<'EOF'
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
rclpy.init(); n = Node("clock_mono", parameter_overrides=[])
last = [None]; back = [0]; total = [0]; worst = [0.0]
def cb(m):
    t = m.clock.sec + m.clock.nanosec * 1e-9
    total[0] += 1
    if last[0] is not None and t < last[0]:
        back[0] += 1; worst[0] = max(worst[0], last[0] - t)
    last[0] = t
n.create_subscription(Clock, "/clock", cb, 100)
import time; t0 = time.time()
while time.time() - t0 < 8: rclpy.spin_once(n, timeout_sec=0.05)
print(f"/clock msgs {total[0]}, backwards {back[0]}, worst jump back {worst[0]*1000:.1f} ms")
EOF
grep -c "jump back in time" /tmp/clock_check.log
kill $SIM; sleep 1; pkill -f "gz sim"
