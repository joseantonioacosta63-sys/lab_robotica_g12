import math

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

import tf2_ros
import tf2_geometry_msgs  # noqa: F401  (registers PoseStamped transform support on Buffer)

from geometry_msgs.msg import TwistStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
# Importamos datos del LIDAR para evitar colisiones
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data

class TurtlebotController(Node):

    def __init__(self):
        super().__init__('robot_controller')

        # Tolerance for reaching the goal
        self.goal_tol = 0.15

        # Initialize internal data
        self.goal = PoseStamped()
        self.goal_received = False
        # Seguimiento de trayectorias
        self.waypoints = []
        self.waypoint_index = 0
        self.path_active = False
        self.path_completed = False

        # TF2 buffer/listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Subscribers / publishers
        self.cmd_vel_pub = self.create_publisher(TwistStamped, 'cmd_vel', 10)
        self.create_subscription(PoseStamped, 'goal_pose', self.goal_callback, 10)
        self.create_subscription(Path, 'path', self.path_callback, 10)

        # Suscripción al LIDAR para evitar colisiones
        self.scan_sub = self.create_subscription(LaserScan, 'scan', self.scan_callback, qos_profile_sensor_data)

        self.get_logger().info('Robot controller started')

        # Commanding the robot at a fixed rate (10Hz),
        self.timer = self.create_timer(0.1, self.command)

        # Distancias (minimas) detectadas en cada sector por el LIDAR 
        self.front_distance = None
        self.left_distance = None
        self.right_distance = None
        self.min_distance = None
        # Estados del algoritmo Bug
        self.nav_state = 'GOAL'
        self.wall_side = 'left'
        self.turn_sign = -1.0

        # Distancia a la meta cuando encontramos un obstáculo
        self.hit_distance = float('inf')

        # Última lectura del LiDAR
        self.last_scan = None
        self.scan_time = None





    def stop_robot(self):
        # Stop turtlebot
        self.get_logger().info('Stop robot')
        self.publish(0.0, 0.0)

    def goal_callback(self, goal):
        self.get_logger().info(
            f'Goal received! x: {goal.pose.position.x:.2f}, y: {goal.pose.position.y:.2f}')
        self.goal = goal
        self.goal_received = True
        self.nav_state = 'GOAL'

    def path_callback(self, path):
        # No reiniciar una trayectoria activa o ya completada
        if self.path_active or self.path_completed:
            return

        if not path.poses:
            return

        # Guardar los waypoints
        self.waypoints = list(path.poses)
        self.waypoint_index = 0
        self.path_active = True

        self.get_logger().info(
            f'Trayectoria recibida: {len(self.waypoints)} puntos'
        )

        # Seleccionar el primer waypoint
        self.goal_callback(self.waypoints[0])

    def scan_callback(self, scan):

        self.last_scan = scan
        self.scan_time = self.get_clock().now()

        front = []
        left = []
        right = []
        valid = []

        for i, distance in enumerate(scan.ranges):

            # Descartar medidas invalidas
            if math.isnan(distance) or distance < scan.range_min:
                continue

            if distance > scan.range_max:
                distance = float('inf')

            # Guardar medidas de todo el LIDAR
            valid.append(distance)

            # Calcular angulo y normalizar entre -pi y pi
            angle = scan.angle_min + i * scan.angle_increment
            angle = math.atan2(math.sin(angle), math.cos(angle))

            # Clasificar las medidas por sectores
            if abs(angle) <= math.radians(30):
                front.append(distance)

            elif math.radians(65) <= angle <= math.radians(105):
                left.append(distance)

            elif -math.radians(105) <= angle <= -math.radians(65):
                right.append(distance)

        # Distancias minimas
        self.front_distance = min(front) if front else None
        self.left_distance = min(left) if left else None
        self.right_distance = min(right) if right else None

        # Distancia minima global
        self.min_distance = min(valid) if valid else None

    def goal_path_clear(self, goal_angle, goal_distance, lookahead=0.65):

        scan = self.last_scan

        if scan is None:
            return False

        # Longitud y semiancho del corredor
        length = min(goal_distance + 0.10, lookahead)
        half_width = 0.17

        # Comprobar que el corredor cabe en el rango del LIDAR
        if math.hypot(length, half_width) > scan.range_max:
            return False

        valid_direction = False

        for i, distance in enumerate(scan.ranges):

            # Descartar medidas invalidas
            if math.isnan(distance) or distance < scan.range_min:
                continue

            laser_angle = (
                scan.angle_min + i * scan.angle_increment
            )

            # Angulo respecto a la direccion del objetivo
            delta = laser_angle - goal_angle
            delta = math.atan2(
                math.sin(delta), math.cos(delta)
            )

            # Comprobar que tenemos medidas hacia el objetivo
            if abs(delta) < math.radians(10):
                valid_direction = True

            # Sin obstaculo dentro del rango del LIDAR
            if distance > scan.range_max:
                continue

            # Proyectar el obstaculo sobre el corredor
            longitudinal = distance * math.cos(delta)
            lateral = distance * math.sin(delta)

            # Obstaculo dentro del corredor
            if (0.0 < longitudinal <= length
                    and abs(lateral) < half_width):

                return False

        return valid_direction

    def command(self):
        
        # Check if we already received data
        if not self.goal_received:
            self.get_logger().info('Goal not received. Waiting...')
            return

        
        # Comprobar si hemos alcanzado el objetivo actual
        if self.goal_reached():

            if self.path_active:
                self.waypoint_index += 1

                # Todavia quedan puntos por recorrer
                if self.waypoint_index < len(self.waypoints):
                    self.get_logger().info(
                        f'Waypoint alcanzado. Siguiente: '
                        f'{self.waypoint_index + 1}/{len(self.waypoints)}'
                    )

                    self.goal_callback(
                        self.waypoints[self.waypoint_index]
                    )
                    return

                # Hemos completado todos los puntos
                self.get_logger().info('TRAYECTORIA COMPLETADA')
                self.path_active = False
                self.path_completed = True

            else:
                self.get_logger().info('GOAL REACHED!!! Stopping!')

            self.nav_state = 'GOAL'
            self.publish(0.0, 0.0)
            self.goal_received = False
            return

        #######################################################################################################
        # Check for collisions                                                                                #
        # Implement control law                                                                               #
        # Note: You could transform next goal to local robot coordinates to compute control law more easily   #
        # Note: You should saturate the maximum angular and linear robot velocities                           #
        #######################################################################################################
        # Comprobar que tenemos datos recientes del LiDAR
        if self.last_scan is None or self.scan_time is None:
            self.publish(0.0, 0.0)
            return

        scan_age = (self.get_clock().now() - self.scan_time).nanoseconds

        if scan_age > 1_000_000_000 or scan_age < 0:
            self.get_logger().warning('LiDAR sin datos recientes')
            self.publish(0.0, 0.0)
            return

        if (self.front_distance is None or self.left_distance is None or self.right_distance is None):
            self.publish(0.0, 0.0)
            return

        # 1. Transformar el objetivo al sistema local del robot
        self.goal.header.stamp = rclpy.time.Time().to_msg()

        try:
            local_goal = self.tf_buffer.transform(
                self.goal, 'base_footprint'
            )
        except (tf2_ros.LookupException,
                tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as ex:
            self.get_logger().warning(f'Problem TF: {ex}')
            self.publish(0.0, 0.0)
            return

        # Calcular distancia 
        x = local_goal.pose.position.x
        y = local_goal.pose.position.y

        distance = math.hypot(x, y)
        angle = math.atan2(y, x)
        linear = 0.0
        angular = 0.0

        # Estado de navegación: GOAL, TURN, FOLLOW
        # Comprobar si podemos abandonar la evasion
        if self.nav_state in ('TURN', 'FOLLOW'):
            # Camino despejado hasta el objetivo
            direct_clear = self.goal_path_clear(angle, distance, distance + 0.10)

            # Camino local despejado
            local_clear = self.goal_path_clear(angle, distance)

            # Hemos progresado respecto al inicio del rodeo
            progress = distance < self.hit_distance - 0.05

            # El robot ya esta orientado aproximadamente hacia el objetivo
            aligned = abs(angle) < math.radians(60)

            # Priorizar la navegacion hacia la meta
            if direct_clear or (local_clear and (progress or aligned)):

                self.nav_state = 'GOAL'
                self.get_logger().info('Camino libre. Volviendo a GOAL')

        # GOAL: navegar hacia el objetivo
        if self.nav_state == 'GOAL':
            # Orientarse hacia el objetivo
            if abs(angle) > 0.30:
                angular = 2.0 * angle
            # Obstaculo frontal
            elif self.front_distance < 0.25:
                self.hit_distance = distance
                # Girar hacia el lado mas libre
                if self.right_distance >= self.left_distance:
                    self.turn_sign = -1.0
                    self.wall_side = 'left'
                else:
                    self.turn_sign = 1.0
                    self.wall_side = 'right'

                self.nav_state = 'TURN'
                angular = 0.8 * self.turn_sign
                self.get_logger().info('GOAL -> TURN')

            # Camino libre
            else:
                linear = min(0.20, 0.5 * distance)
                linear *= math.cos(angle)
                angular = 2.0 * angle

        # TURN: buscar una direccion libre
        elif self.nav_state == 'TURN':
            if self.front_distance < 0.30:
                angular = 0.8 * self.turn_sign
            else:
                self.nav_state = 'FOLLOW'
                self.get_logger().info('TURN -> FOLLOW')

        # FOLLOW: bordear el obstaculo
        elif self.nav_state == 'FOLLOW':
            # Obstaculo delante
            if self.front_distance < 0.25:
                self.nav_state = 'TURN'
                angular = 0.8 * self.turn_sign

            else:
                # Seleccionar la pared que seguimos
                if self.wall_side == 'left':
                    side = self.left_distance
                    sign = 1.0
                else:
                    side = self.right_distance
                    sign = -1.0
                # Recuperar la pared si perdemos el contorno
                if side > 0.40:
                    linear = 0.10
                    angular = 0.35 * sign
                # Mantener una distancia lateral de 0.23 m
                else:
                    linear = 0.12
                    angular = 2.0 * sign * (side - 0.23)

		              
	# Saturaciones y seguridad
        
        # Saturaciones de velocidad
        linear = max(0.0, min(0.20, linear))
        angular = max(-0.8, min(0.8, angular))

        # Seguridad: detener el avance si no hay datos LiDAR
        if self.min_distance is None:
            linear = 0.0
            angular = 0.0

        # Proteger frente a obstaculos muy cercanos
        elif self.min_distance <= 0.12:
            linear = 0.0

        # Controlar la distancia frontal
        elif self.front_distance <= 0.18:
            linear = 0.0

        elif self.front_distance < 0.30:
            linear *= (self.front_distance - 0.18) / 0.12

        # Publicar una sola orden de velocidad
        self.publish(linear, angular)



    def goal_reached(self):
        # Return True if the goal was reached, False otherwise

        if self.goal_received:
            # Update the goal timestamp to avoid issues with the TF transform
            self.goal.header.stamp = rclpy.time.Time().to_msg()

            try:
                pose_transformed = self.tf_buffer.transform(self.goal, 'base_footprint')
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as ex:
                self.get_logger().info(f'Problem TF: {ex}')
                return False

            goal_distance = math.sqrt(pose_transformed.pose.position.x ** 2 + pose_transformed.pose.position.y ** 2)
            if goal_distance < self.goal_tol:
                return True

        return False

    def publish(self, lin_vel, ang_vel):

        # Twist is a datatype for velocity
        move_cmd = TwistStamped()
        move_cmd.header.stamp = rclpy.time.Time().to_msg()
        move_cmd.twist.linear.x = lin_vel
        move_cmd.twist.angular.z = ang_vel

        self.get_logger().info(f'Commanding lv: {lin_vel:.2f}, av: {ang_vel:.2f}')
        self.cmd_vel_pub.publish(move_cmd)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)

    robot = TurtlebotController()

    # Tell user how to stop TurtleBot
    robot.get_logger().info('To stop robot CTRL + C')

    try:
        rclpy.spin(robot)
    except KeyboardInterrupt:
        pass

    # What to do when you CTRL + C
    robot.stop_robot()

    robot.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
