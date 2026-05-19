#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_srvs.srv import Trigger
import yaml
import math

class AutonomousMissionNode(Node):
    def __init__(self):
        super().__init__('autonomous_mission_node')
        
        # Inicializamos el Simple Commander de Nav2
        self.navigator = BasicNavigator()

        # Declaramos el parámetro para la ruta del archivo YAML
        self.declare_parameter('waypoints_file', '/home/dickson/proyecto_final/src/basic_dif_bot_description/config/waypoints.yaml')

        # Creamos el Servicio ROS 2 (Tipo: Trigger)
        self.srv = self.create_service(Trigger, 'start_mission', self.start_mission_callback)
        self.mission_timer = None  # Variable para nuestro temporizador seguro
        
        self.get_logger().info('==================================================')
        self.get_logger().info('🤖 Nodo de Misión Autónoma Listo.')
        self.get_logger().info('Esperando comando... Ejecuta:')
        self.get_logger().info('ros2 service call /start_mission std_srvs/srv/Trigger')
        self.get_logger().info('==================================================')

    def euler_to_quaternion(self, yaw):
        """Convierte ángulo de Euler (Yaw) a Cuaternión para Nav2"""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        return 0.0, 0.0, sy, cy

    def start_mission_callback(self, request, response):
        """Callback que se ejecuta al llamar al servicio"""
        self.get_logger().info('¡Solicitud de misión recibida! Iniciando secuencia en 1 segundo...')
        
        # En lugar de threading, creamos un Timer que ejecuta la misión en 1 segundo.
        # Esto evita el bug de colapso de memoria de rclpy.
        self.mission_timer = self.create_timer(1.0, self.timer_callback)

        response.success = True
        response.message = 'Misión programada. Observa RViz y Gazebo.'
        return response

    def timer_callback(self):
        """Este timer actúa como un puente seguro hacia el hilo principal"""
        # 1. Cancelamos el timer para que no se repita en bucle (One-Shot)
        self.mission_timer.cancel()
        # 2. Ejecutamos la misión
        self.execute_mission()

    def execute_mission(self):
        """Lee el YAML, procesa coordenadas y envía la orden a Nav2"""
        file_path = self.get_parameter('waypoints_file').get_parameter_value().string_value

        # 1. Leer el archivo YAML
        try:
            with open(file_path, 'r') as file:
                data = yaml.safe_load(file)
                wp_list = data['waypoints']
        except Exception as e:
            self.get_logger().error(f'Error al leer el archivo YAML: {e}')
            return

        self.get_logger().info('Conectando con Nav2...')
        # Como estamos en el hilo principal, esto es 100% seguro
        self.navigator.waitUntilNav2Active()

        # 2. Convertir los datos del YAML a formato PoseStamped
        waypoints = []
        for wp in wp_list:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.navigator.get_clock().now().to_msg()
            pose.pose.position.x = float(wp['x'])
            pose.pose.position.y = float(wp['y'])
            
            qx, qy, qz, qw = self.euler_to_quaternion(float(wp['theta']))
            pose.pose.orientation.x = qx
            pose.pose.orientation.y = qy
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            
            waypoints.append(pose)

        self.get_logger().info(f'Enviando {len(waypoints)} waypoints al planificador...')
        
        # 3. Enviar la ruta completa usando followWaypoints
        self.navigator.followWaypoints(waypoints)

        # 4. Bucle de Feedback
        i = 0
        # isTaskComplete() internamente hace un pequeño "spin" de 0.1 segundos, 
        # así que no necesitamos usar time.sleep()
        while not self.navigator.isTaskComplete():
            i += 1
            feedback = self.navigator.getFeedback()
            # Imprimimos cada ~2 segundos (20 iteraciones de 0.1s)
            if feedback and i % 20 == 0: 
                self.get_logger().info(f'Dirigiéndose al waypoint {feedback.current_waypoint + 1} de {len(waypoints)}...')

        # 5. Resultado final
        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('🏆 ¡MISIÓN COMPLETADA CON ÉXITO!')
        elif result == TaskResult.CANCELED:
            self.get_logger().warn('⚠️ La misión fue cancelada.')
        elif result == TaskResult.FAILED:
            self.get_logger().error('❌ ¡La misión falló!')

def main(args=None):
    rclpy.init(args=args)
    node = AutonomousMissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()