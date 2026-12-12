#!/usr/bin/env python3
"""Conduite automatique du robot rbot avec évitement d'obstacles (LiDAR).

Le robot avance tout droit. Quand un obstacle est trop proche devant lui,
il tourne vers le côté le plus dégagé, puis repart.
Tous les temps sont en temps SIMULÉ (use_sim_time).

Usage (dans le container de simulation) :
    python3 explore.py [durée_en_secondes_simulées]      (défaut : 120)
"""
import math
import sys

import rclpy
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

LINEAR_SPEED = 0.3      # m/s
ANGULAR_SPEED = 0.5     # rad/s
STOP_DISTANCE = 1.0     # m : obstacle devant -> on tourne
CLEAR_DISTANCE = 2.0    # m : devant dégagé -> on repart
SIDE_DISTANCE = 0.8     # m : on s'écarte d'un mur trop proche sur le côté
FRONT_HALF_ANGLE = math.radians(30)
SIDE_MAX_ANGLE = math.radians(90)
FAR = 25.0


def sector_mins(ranges, angle_min, angle_inc, range_min, range_max):
    """Distance minimale devant, à gauche et à droite du robot (en mètres)."""
    front = left = right = FAR
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i * angle_inc
        a = math.atan2(math.sin(a), math.cos(a))      # ramène dans [-pi, pi]
        if abs(a) <= FRONT_HALF_ANGLE:
            front = min(front, r)
        elif FRONT_HALF_ANGLE < a <= SIDE_MAX_ANGLE:
            left = min(left, r)
        elif -SIDE_MAX_ANGLE <= a < -FRONT_HALF_ANGLE:
            right = min(right, r)
    return front, left, right


class Explorer(Node):
    def __init__(self, duration):
        super().__init__(
            "explorer",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        self.duration = duration
        self.t0 = None
        self.last_log = 0.0
        self.sectors = None
        self.turn_dir = 0          # +1 gauche, -1 droite, 0 pas de rotation
        self.done = False
        self.stop_count = 0
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.create_timer(0.1, self.tick)

    def on_scan(self, msg):
        self.sectors = sector_mins(
            msg.ranges, msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max
        )

    def publish(self, linear, angular):
        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"
        cmd.twist.linear.x = float(linear)
        cmd.twist.angular.z = float(angular)
        self.pub.publish(cmd)

    def tick(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.t0 is None:
            if now <= 0.0:
                return
            self.t0 = now
            self.get_logger().info("Conduite automatique démarrée.")
        elapsed = now - self.t0

        if elapsed >= self.duration:
            self.publish(0.0, 0.0)
            self.stop_count += 1
            if self.stop_count >= 10:
                self.get_logger().info(f"Terminé après {elapsed:.0f} s simulées.")
                self.done = True
            return

        if self.sectors is None:
            self.publish(0.0, 0.0)
            return

        front, left, right = self.sectors
        linear = 0.0
        angular = 0.0

        if self.turn_dir != 0:
            if front > CLEAR_DISTANCE:
                self.turn_dir = 0
            else:
                angular = ANGULAR_SPEED * self.turn_dir
        elif front < STOP_DISTANCE:
            self.turn_dir = 1 if left >= right else -1
            angular = ANGULAR_SPEED * self.turn_dir
        else:
            linear = LINEAR_SPEED
            if left < SIDE_DISTANCE:
                angular = -0.2
            elif right < SIDE_DISTANCE:
                angular = 0.2

        self.publish(linear, angular)

        if elapsed - self.last_log >= 10.0:
            self.last_log = elapsed
            self.get_logger().info(
                f"t={elapsed:5.0f}s  devant={front:5.2f} m  gauche={left:5.2f} m  droite={right:5.2f} m"
            )


def main():
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
    rclpy.init()
    node = Explorer(duration)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
