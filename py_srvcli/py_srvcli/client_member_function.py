import sys

import rclpy
from rclpy.node import Node
from tutorial_interfaces.srv import AddThreeInts


class MinimalClientAsync(Node):

    def __init__(self):
        super().__init__('minimal_client_async')

        self.cli = self.create_client(
            AddThreeInts,
            'add_three_ints'
        )

        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Esperando al servidor...')

        self.req = AddThreeInts.Request()

    def send_request(self, a, b, c):
        self.req.a = a
        self.req.b = b
        self.req.c = c

        return self.cli.call_async(self.req)


def main(args=None):
    rclpy.init(args=args)
    print(f'Argumentos recibidos: {sys.argv}')
    if len(sys.argv) != 4:
        print('Uso: ros2 run py_srvcli client A B C')
        rclpy.shutdown()
        return

    node = MinimalClientAsync()

    try:
        a = int(sys.argv[1])
        b = int(sys.argv[2])
        c = int(sys.argv[3])
        future = node.send_request(a, b, c)

        rclpy.spin_until_future_complete(node, future)

        if future.result() is not None:
            response = future.result()
            node.get_logger().info(
                f'Resultado: {a} + {b} + {c} = {response.sum}'
            )
        else:
            node.get_logger().error(
                f'Error al llamar al servicio: {future.exception()}'
            )

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()