import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray # Ajustar según el tipo de mensaje del sensor de suelo
import math
import random

class QupaSocialLearningNode(Node):
    def __init__(self):
        super().__init__('qupa_social_node')
        
        # --- 1. PARÁMETROS DEL MODELO ---
        self.m = 0.0 # contador de ejecuciones
        self.learn_count_b = 0.0 # contador de tareas de tipo azul
        self.learn_count_g = 0.0 # contador de tareas de tipo verde
        self.state = "EXPLORE" # estado iniccial de la FSM
        self.current_target_type = "NONE"
        
        # Constantes del modelo, variables de aprendizaje y recompensa
        self.GAMMA = 1.0
        self.N_MAX = 12.0
        self.ALPHA_SOCIAL = 0.9
        self.BETA_SOCIAL = 0.8
        
        # --- 2. PARÁMETROS DE NAVEGACIÓN ---
        self.BASE_SPEED = 0.15  # m/s velocidad de movimiento
        self.TURN_GAIN = 0.6    # rad/s giro base para evasión
        self.THRESHOLD = 0.15   # Umbral de sensores para la evasion
        self.AVOID_TICKS = 5    # Persistencia de la maniobra, tiempo que se da para evadir efectivamente 
        
        # Variables de control de evasión de obstaculos
        self.avoid_counter = 0
        self.avoid_v_lin = 0.0
        self.avoid_v_ang = 0.0
        self.last_scan_ranges = [0.0] * 6 # Consideramos 6 sectores IR o Laser

        # --- 3. INFRAESTRUCTURA ROS 2 ---
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # Suscriptores
        # Si el robot usa LaserScan (Lidar o IR emulado)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, 10)
        # Si el robot usa un array de Floats para IR (común en QUPA) cambiar a Float32MultiArray si es necesario
        
        # Timer de control (10Hz)
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info("Nodo QUPA Social Learning con Evasión Iniciado")

    # --- MÉTODOS DE SOPORTE ---
    def clamp(self, x, min_val, max_val):
        return max(min_val, min(max_val, x))

    def scan_callback(self, msg):
        # Simplificamos el scan a 6 zonas: Frontal, Front-Der, Front-Izq, Derecha, Izquierda, Atrás
        # Esto debe ajustarse según cómo estén montados los sensores en el QUPA físico
        if len(msg.ranges) >= 6:
            self.last_scan_ranges = msg.ranges[:6]

    def drive_avoidance(self):
        """
        Lógica de evasión reactiva basada en tu controlador Lua.
        Retorna (linear_x, angular_z)
        """
        # Si estamos en medio de una tarea, no evadimos el robot está estático
        if self.state in ["EXECUTE", "EVALUATE"]:
            return 0.0, 0.0

        # Persistencia de la maniobra de giro
        if self.avoid_counter > 0:
            self.avoid_counter -= 1
            return self.avoid_v_lin, self.avoid_v_ang

        # Mapeo de lecturas (Asumiendo 0=F, 1=FR, 2=FL, 3=R, 4=L)
        # Nota: En ROS LaserScan, los valores suelen ser distancias (metros). 
        # Si tus sensores IR devuelven 0 a 1 (proximidad), esta lógica es directa.
        r = self.last_scan_ranges
        val_f, val_fr, val_fl, val_r, val_l = r[0], r[1], r[2], r[3], r[4]
        
        mag = max(val_f, val_fr, val_fl, val_r, val_l)

        if mag > self.THRESHOLD:
            # Estrategia de frenado (Speed Factor)
            speed_factor = max(0.1, 1.0 - mag)
            v_lin = self.BASE_SPEED * speed_factor
            
            # Decisión de dirección
            if val_fr > val_fl or val_r > val_l:
                v_ang = self.TURN_GAIN  # Girar Izquierda
            else:
                v_ang = -self.TURN_GAIN # Girar Derecha

            # Caso crítico: Obstáculo frontal directo
            if val_f > 0.7:
                v_ang = self.TURN_GAIN * 2
                self.avoid_counter = self.AVOID_TICKS * 2
            else:
                self.avoid_counter = self.AVOID_TICKS

            self.avoid_v_lin = v_lin
            self.avoid_v_ang = v_ang
            return v_lin, v_ang

        # Camino despejado
        return self.BASE_SPEED, 0.0

    # --- BUCLE PRINCIPAL FSM ---
    def control_loop(self):
        # 1. Obtener comandos de navegación/evasión
        v_lin, v_ang = self.drive_avoidance()
        
        msg = Twist()

        if self.state == "EXPLORE":
            msg.linear.x = v_lin
            msg.angular.z = v_ang
            
            # Aquí iría la transición a EVALUATE al detectar suelo
            # if self.get_ground_task() != "NONE": self.state = "EVALUATE"

        elif self.state == "EVALUATE":
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            # Lógica de temporización de evaluación...

        elif self.state == "EXECUTE":
            msg.linear.x = 0.0
            msg.angular.z = 0.0
            # Lógica de conteo de tiempo de tarea y LEDS...

        self.cmd_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = QupaSocialLearningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()