# Copyright 2026 Sun
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""A minimal ROS 2 node that logs a message once per second."""

import rclpy
from rclpy.node import Node


class HelloNode(Node):
    """Print a numbered message from a ROS 2 timer."""

    def __init__(self):
        super().__init__('hello_node')
        self._count = 0
        self.create_timer(1.0, self.timer_callback)
        self.get_logger().info('HelloNode started')

    def timer_callback(self):
        """Run once per second while the node is spinning."""
        self._count += 1
        self.get_logger().info(f'Hello ROS 2, count={self._count}')


def main(args=None):
    """Create the node, spin it, and shut it down cleanly."""
    rclpy.init(args=args)
    node = HelloNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
