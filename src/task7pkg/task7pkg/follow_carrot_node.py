import math
import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Pose2D
from geometry_msgs.msg import Twist


def wrap_angle(a):
    # Normaliza a [-pi, pi]
    return math.atan2(math.sin(a), math.cos(a))


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


class MiNodo(Node):
    def __init__(self):
        super().__init__('mi_nodo')

        # --- Parámetros (AJUSTAR a los valores usados en el ESP32) ---
        self.KP_THETA = 4.0      # [1/s]   placeholder
        self.W_MAX = 0.5         # [rad/s] placeholder
        self.V_REF = 0.1         # [m/s]
        self.TOL_ANGLE = 0.05    # [rad]
        self.TOL_DIST = 0.05     # [m]

        # Waypoints (x, y) locales, igual que en task5 (poner tu path real)
        self.path = [(0.5, 0.0), (0.0, 0.5), (0.0, 0.5),(0.0, 0.5)]
        self.num_points = len(self.path)

        # --- Estado de la máquina ---
        self.state = 0
        self.current_point = 0
        self.pose = None          # última Pose2D recibida
        self.theta_d = 0.0
        self.theta0 = 0.0
        self.xd = 0.0
        self.yd = 0.0

        # Subscribers
        self.pose_subscriber = self.create_subscription(
            Pose2D, "/Pose2D", self.pose_callback, 10)
        # Publishers
        self.vel_publisher = self.create_publisher(Twist, "/cmd_vel", 10)

        # Timer de control: 20 Hz
        self.publish_timer = self.create_timer(0.05, self.publish_callback)

    def pose_callback(self, msg):
        self.pose = msg

    def send_vel(self, v, w):
        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.vel_publisher.publish(cmd)

    def publish_callback(self):
        # No hacer nada hasta recibir la primera pose
        if self.pose is None:
            return

        p = self.pose

        if self.state == 0:
            # Origen del tramo y waypoint local -> global
            x0, y0, th0 = p.x, p.y, p.theta
            wp = self.path[self.current_point]
            self.xd = x0 + wp[0] * math.cos(th0) - wp[1] * math.sin(th0)
            self.yd = y0 + wp[0] * math.sin(th0) + wp[1] * math.cos(th0)
            self.theta_d = math.atan2(self.yd - p.y, self.xd - p.x)
            self.state = 1

        elif self.state == 1:  # Giro hacia el objetivo
            e = wrap_angle(self.theta_d - p.theta)
            w = clamp(self.KP_THETA * e, -self.W_MAX, self.W_MAX)
            self.send_vel(0.0, w)

            if abs(e) < self.TOL_ANGLE:
                self.send_vel(0.0, 0.0)
                self.theta0 = p.theta
                self.state = 2

        elif self.state == 2:  # Avance con mantenimiento de orientación
            e = wrap_angle(self.theta0 - p.theta)
            w = clamp(self.KP_THETA * e, -self.W_MAX, self.W_MAX)

            d = math.hypot(self.xd - p.x, self.yd - p.y)

            if d >= self.TOL_DIST:
                self.send_vel(self.V_REF, w)
            else:
                self.send_vel(0.0, 0.0)
                self.state = 3

        elif self.state == 3:  # Siguiente waypoint
            self.current_point += 1
            if self.current_point >= self.num_points:
                self.current_point = 0
                self.state = 4
            else:
                self.state = 0

        elif self.state == 4:  # Trayectoria completada
            self.send_vel(0.0, 0.0)


def main(args=None):
    rclpy.init(args=args)
    nodo = MiNodo()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()