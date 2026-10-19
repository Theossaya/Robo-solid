#!/usr/bin/env python3
"""SIM-ONLY stand-in for the dock charger and the robot's battery monitor (F5).

On the real robot, "docked" is confirmed electrically: the charger sees the contacts close and the battery monitor
reports charging current. Here the two dock pads carry Gazebo contact sensors (world side, tools/gen_world.py). The
real pads are spring-loaded (10 mm travel, assumption A) so both close together; Gazebo's pads are rigid, so the
first pad touched stands for "circuit closed". Whether BOTH robot contacts really sit within the travel is checked
independently against ground truth by mission_test.py. While a pad is touched this node publishes
sensor_msgs/BatteryState with positive (charging) current on /battery_state, which opennav_docking's
SimpleChargingDock reads with use_battery_status: true. No ground truth is used here.
"""
import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from sensor_msgs.msg import BatteryState

ROBOT = "inspection_rover"       # model name given at spawn (rover_bringup/launch/sim.launch.py)
HOLD_S = 0.3                     # a pad counts as touched for this long after its last contact message


class SimCharger(Node):
    def __init__(self):
        super().__init__("sim_charger", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.last = {"l": None, "r": None}
        for side in self.last:
            self.create_subscription(Contacts, f"/dock/contact_{side}", lambda m, s=side: self.on_contact(s, m), 10)
        self.pub = self.create_publisher(BatteryState, "battery_state", 10)
        self.create_timer(0.1, self.tick)
        self.charging = False

    def on_contact(self, side, msg):
        if any(ROBOT in c.collision1.name or ROBOT in c.collision2.name for c in msg.contacts):
            self.last[side] = self.get_clock().now()

    def tick(self):
        now = self.get_clock().now()
        touched = [t is not None and (now - t).nanoseconds * 1e-9 < HOLD_S for t in self.last.values()]
        charging = any(touched)
        if charging != self.charging:
            self.get_logger().info("contacts closed: charging" if charging else "contacts open")
            self.charging = charging
        b = BatteryState()
        b.header.stamp = now.to_msg()
        b.voltage, b.percentage, b.present = 25.2, 0.8, True
        b.current = 2.0 if charging else -1.0
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_CHARGING if charging else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.pub.publish(b)


def main():
    rclpy.init()
    n = SimCharger()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == "__main__":
    main()
