import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
import math
import tf_transformations # Requiere: sudo apt install ros-<distro>-tf-transformations

class MecanumOdometryNode(Node):
    def __init__(self):
        super().__init__('mecanum_odometry_node')

        # --- Parámetros de la geometría del robot ---
        # Como la velocidad ya está en m/s, YA NO necesitamos el radio de la rueda.
        # Solo necesitamos las distancias del centro a las ruedas.
        self.lx = 0.30            # Distancia del centro del robot a la rueda en el eje X (Metros)
        self.ly = 0.22            # Distancia del centro del robot a la rueda en el eje Y (Metros)

        # Variables de estado (posición global del robot en el mapa)
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_time = self.get_clock().now()

        # Suscriptor: Lee las velocidades de tus ruedas en m/s
        self.subscription = self.create_subscription(
            Float32MultiArray,
            '/wheel_velocities2', # El tópico que especificaste
            self.wheel_velocity_callback,
            10
        )

        # Publicadores: Odom y TF para Nav2
        self.odom_pub = self.create_publisher(Odometry, '/paco_odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.get_logger().info("Nodo de odometría mecanum (m/s) iniciado para Nav2.")

    def wheel_velocity_callback(self, msg):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9
        
        # Extraemos velocidades lineales de las ruedas (en m/s)
        # El orden especificado es: FL, FR, BL, BR
        if len(msg.data) < 4:
            self.get_logger().error("El arreglo Float32MultiArray debe contener 4 velocidades.")
            return

        v_fl = msg.data[0]
        v_fr = msg.data[1]
        v_bl = msg.data[2]
        v_br = msg.data[3]

        # 1. Cinemática Directa (simplificada porque ya estamos en m/s)
        # Convertimos las velocidades de las ruedas a velocidades del chasis (Vx, Vy, Wz)
        geom_factor = self.lx + self.ly

        vx = (v_fl + v_fr + v_bl + v_br) / 4.0
        vy = (-v_fl + v_fr + v_bl - v_br) / 4.0
        vth = (-v_fl + v_fr - v_bl + v_br) / (4.0 * geom_factor)

        # 2. Calcular el desplazamiento en el mundo global considerando la rotación actual
        delta_x = (vx * math.cos(self.th) - vy * math.sin(self.th)) * dt
        delta_y = (vx * math.sin(self.th) + vy * math.cos(self.th)) * dt
        delta_th = vth * dt

        # 3. Actualizar la posición global
        self.x += delta_x
        self.y += delta_y
        self.th += delta_th
        self.last_time = current_time

        # Convertir ángulo theta (yaw) a un Quaternion de ROS 2
        q = tf_transformations.quaternion_from_euler(0.0, 0.0, self.th)

        # 4. Publicar la Transformada (TF Tree: odom -> base_link)
        # Esto es ESTRICTAMENTE NECESARIO para Nav2
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]
        self.tf_broadcaster.sendTransform(t)

        # 5. Publicar el mensaje Odometry
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # Asignar la posición calculada
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = q[0]
        odom.pose.pose.orientation.y = q[1]
        odom.pose.pose.orientation.z = q[2]
        odom.pose.pose.orientation.w = q[3]

        # Covarianza básica para Nav2 (diagonal principal con valores pequeños)
        # Esto evita que EKF (robot_localization) descarte el mensaje
        odom.pose.covariance[0] = 0.01   # X
        odom.pose.covariance[7] = 0.01   # Y
        odom.pose.covariance[14] = 1e-9  # Z (no nos movemos en Z)
        odom.pose.covariance[21] = 1e-9  # Roll
        odom.pose.covariance[28] = 1e-9  # Pitch
        odom.pose.covariance[35] = 0.01  # Yaw

        # Asignar la velocidad instantánea calculada
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = vth

        # Covarianza básica para la velocidad
        odom.twist.covariance[0] = 0.01
        odom.twist.covariance[7] = 0.01
        odom.twist.covariance[14] = 1e-9
        odom.twist.covariance[21] = 1e-9
        odom.twist.covariance[28] = 1e-9
        odom.twist.covariance[35] = 0.01

        self.odom_pub.publish(odom)

def main(args=None):
    rclpy.init(args=args)
    node = MecanumOdometryNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
