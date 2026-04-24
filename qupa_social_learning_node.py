import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan, rcl_interfaces # O mensajes personalizados de QUPA
from std_msgs.msg import ColorRGBA
import math
import random

class QupaSocialLearningNode(Node):
    def __init__(self):
        super().__init__('qupa_social_node')
        
        # --- PARÁMETROS DEL MODELO (Migrados de Lua) ---
        self.m = 0.0
        self.learn_count_b = 0.0
        self.learn_count_g = 0.0
        self.state = "EXPLORE"
        self.current_target_type = "NONE"
        
        # Constantes
        self.GAMMA = 1.0
        self.N_MAX = 12.0
        self.BASE_SPEED = 0.15  # En ROS2 las unicades son es m/s se realiza conversión de 7.0 cm/seg en Lua
        self.TURN_GAIN = 0.5    # rad/s en ROS2, ajustarlo con las unidades de Lua
        self.ALPHA_SOCIAL = 0.9
        self.BETA_SOCIAL = 0.8
        # Contantes de tiempo de tareas
        self.TIME_MAX = 180 # Se definen en segundos, 
        self.TIME_MIN = 24 # Se define en segundos, tiempo minimo de ejecucion que puede alcanzar en la tarea.
        
        # --- INFRAESTRUCTURA ROS2 ---
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        
        # Suscriptores (Asumimos tópicos estándar de QUPA)
        self.create_subscription(LaserScan, 'scan', self.scan_callback, 10)
        # El sensor de suelo y cámara omnidireccional dependerán de qupa_msgs
        
        # Timer de control (Equivalente a T_TICKS_PER_SEC = 10.0)
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info("Nodo QUPA Social Learning Iniciado")

    # --- MÉTODOS DE SOPORTE ---
    def clamp(self, x, min_val, max_val):
        return max(min_val, min(max_val, x))

    def set_velocity(self, linear, angular):
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(angular)
        self.cmd_pub.publish(msg)

    def scan_callback(self, msg):
        # Aquí procesaríamos la evasión de obstáculos
        self.last_scan = msg

    # --- LÓGICA DE APRENDIZAJE ---
    def calculate_service_time(self, n_count):
        if n_count <= 0: return 180 * 10 # W_STD * Ticks
        c = self.N_MAX / 2.0
        sigmoid = 1.0 / (1.0 + math.exp(-(n_count - c)))
        # Simplificación para el primer test
        return int((180 - (180 / 1.1538) * sigmoid) * 10)

    # --- BUCLE PRINCIPAL (El 'step' de Lua) ---
    def control_loop(self):
        # 1. Actualizar decaimiento por distancia (Requiere Odometría)
        # self.apply_distance_decay()

        if self.state == "EXPLORE":
            # Lógica de navegación básica
            self.set_velocity(self.BASE_SPEED, 0.0)
            
            # Simulación de detección de tarea (aquí leeríamos el sensor de suelo real)
            # if self.get_ground_task() != "NONE":
            #    self.state = "EVALUATE"

        elif self.state == "EXECUTE":
            self.set_velocity(0.0, 0.0)
            # Conteo de tiempo y lógica social...
            pass

        # ... Resto de estados mapeados ...