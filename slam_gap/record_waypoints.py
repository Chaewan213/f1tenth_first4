import math
import rclpy
from pathlib import Path
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class WaypointRecorder(Node):

    def __init__(self):
        super().__init__('waypoint_recorder')

        self.buffer = Buffer()
        self.listener = TransformListener(
            self.buffer, self
        )

        self.last_point = None
        self.interval = 0.10

        path = Path(__file__).parent / 'waypoints.csv'
        self.file = open(path, 'w')

        self.timer = self.create_timer(
            0.05, self.record
        )

        self.get_logger().info(
            'Waypoint recording started'
        )

    def record(self):

        try:
            tf = self.buffer.lookup_transform(
                'map', 'base_link', Time()
            )
        except Exception:
            return

        stamp = Time.from_msg(tf.header.stamp)
        now = self.get_clock().now()

        if now.nanoseconds == 0:
            return

        age = (now - stamp).nanoseconds / 1e9

        if abs(age) > 1.0:
            return

        x = tf.transform.translation.x
        y = tf.transform.translation.y

        if self.last_point is not None:
            distance = math.hypot(
                x - self.last_point[0],
                y - self.last_point[1]
            )

            if distance < self.interval:
                return

        self.file.write(f'{x:.6f},{y:.6f}\n')
        self.file.flush()

        self.last_point = (x, y)

        self.get_logger().info(
            f'Waypoint: {x:.3f}, {y:.3f}'
        )


def main():
    rclpy.init()
    node = WaypointRecorder()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.file.close()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
