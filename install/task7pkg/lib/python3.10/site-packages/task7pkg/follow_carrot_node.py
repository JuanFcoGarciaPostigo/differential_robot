import math
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose2D
from geometry_msgs.msg import Twist


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class MiNodo(Node):

    def __init__(self):
        super().__init__('mi_nodo')

        # Parámetros de navegación
        self.KP_THETA = 1.5
        self.W_MAX = 0.5
        self.V_REF = 0.1

        self.LOOKAHEAD = 0.08  # Radio de aceptación intermedio [m]
        self.GOAL_TOL = 0.05   # Tolerancia del último punto [m]

        # Waypoints locales
        self.path = [
            (0.5, 0.0),
            (0.0, 0.5),
            (0.0, 0.0)
        ]

        self.num_points = len(self.path)

        # Estado de navegación
        self.state = 0
        self.current_point = 0

        self.pose = None
        self.x0 = 0.0
        self.y0 = 0.0
        self.theta0 = 0.0

        self.xd = 0.0
        self.yd = 0.0

        # ROS 2
        self.pose_subscriber = self.create_subscription(
            Pose2D, '/Pose2D', self.pose_callback, 10
        )

        self.vel_publisher = self.create_publisher(
            Twist, '/cmd_vel', 10
        )

        self.publish_timer = self.create_timer(
            0.05, self.publish_callback
        )

    def pose_callback(self, msg):
        self.pose = msg

    def send_vel(self, v, w):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.vel_publisher.publish(cmd)

    def publish_callback(self):

        if self.pose is None:
            return

        p = self.pose

        # Estado 0: preparar waypoint
        if self.state == 0:

            if self.current_point == 0:
                self.x0 = p.x
                self.y0 = p.y
                self.theta0 = p.theta

            wp = self.path[self.current_point]

            # Transformar waypoint local a coordenadas globales
            self.xd = (
                self.x0
                + wp[0] * math.cos(self.theta0)
                - wp[1] * math.sin(self.theta0)
            )

            self.yd = (
                self.y0
                + wp[0] * math.sin(self.theta0)
                + wp[1] * math.cos(self.theta0)
            )

            # Solo girar parado al inicio
            self.state = 1 if self.current_point == 0 else 2

        # Estado 1: orientarse hacia el primer waypoint
        if self.state == 1:

            theta_d = math.atan2(
                self.yd - p.y,
                self.xd - p.x
            )

            e = wrap_angle(theta_d - p.theta)

            if abs(e) < 0.03:
                self.send_vel(0.0, 0.0)
                self.state = 2
            else:
                w = clamp(
                    self.KP_THETA * e,
                    -self.W_MAX,
                    self.W_MAX
                )
                self.send_vel(0.0, w)

        # Estado 2: seguimiento continuo del waypoint
        if self.state == 2:

            dx = self.xd - p.x
            dy = self.yd - p.y

            d = math.hypot(dx, dy)

            theta_d = math.atan2(dy, dx)
            e = wrap_angle(theta_d - p.theta)

            is_last = self.current_point == self.num_points - 1

            radius = self.GOAL_TOL if is_last else self.LOOKAHEAD

            if d >= radius:

                w = clamp(
                    self.KP_THETA * e,
                    -self.W_MAX,
                    self.W_MAX
                )

                # Reducir velocidad si está desalineado
                v = self.V_REF * max(0.0, math.cos(e))

                self.send_vel(v, w)

            else:

                if is_last:
                    self.send_vel(0.0, 0.0)

                self.state = 3

        # Estado 3: siguiente waypoint
        if self.state == 3:

            self.current_point += 1

            if self.current_point >= self.num_points:
                self.current_point = 0
                self.state = 4
            else:
                self.state = 0

        # Estado 4: trayectoria completada
        if self.state == 4:
            self.send_vel(0.0, 0.0)


def main(args=None):

    rclpy.init(args=args)

    nodo = MiNodo()

    try:
        rclpy.spin(nodo)

    except KeyboardInterrupt:
        pass

    finally:
        nodo.send_vel(0.0, 0.0)
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
