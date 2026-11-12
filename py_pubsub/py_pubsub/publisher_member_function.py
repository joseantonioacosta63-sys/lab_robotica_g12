import rclpy
from rclpy.node import Node
from tutorial_interfaces.msg import Num


class MinimalPublisher(Node):

    def __init__(self):
        super().__init__('minimal_publisher')

        self.publisher_ = self.create_publisher(
            Num, 'topic', 10
        )

        self.timer = self.create_timer(
            1.0, self.timer_callback
        )

        self.i = 0

    def timer_callback(self):
      msg = Num()
      msg.num = self.i

      self.publisher_.publish(msg)
      self.get_logger().info(f'Publicado: {msg.num}')

      self.i += 1


def main(args=None):
    rclpy.init(args=args)

    node = MinimalPublisher()

    rclpy.spin(node)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
