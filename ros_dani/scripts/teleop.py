#!/usr/bin/env python
# license removed for brevity
import rospy
from geometry_msgs.msg import Twist
import serial
import time
import threading

class WheelVelocityNode:
    def __init__(self):
        # Constantes del robot
        self.r = 0.5  # Radio de la rueda
        self.b = 1.0  # Distancia entre ruedas

        # Configuración del puerto serial
        self.serial_port = serial.Serial()
        self.serial_port.baudrate = 115200
        self.serial_port.port = "/dev/ttyUSB0"

        self.open_serial_port()

        # Inicializar nodo ROS
        rospy.init_node('wheel_velocity_node', anonymous=True)

        # Publicador y suscriptor
        self.pub_real_vel = rospy.Publisher('/wheel_velocities', Twist, queue_size=10)
        rospy.Subscriber('/cmd_vel', Twist, self.cmd_vel_callback)

        

    def open_serial_port(self):
        # Abre el puerto serial con reintentos.
        while not self.serial_port.is_open:
            try:
                self.serial_port.open()
                rospy.loginfo("Serial port open")
            except Exception as e:
                rospy.logwarn(f"Error opening serial port: {e}")
                time.sleep(0.5)

    def cmd_vel_callback(self, message):
        # Callback para procesar el mensaje de /cmd_vel.
        vel_x = message.linear.x
        ang_z = message.angular.z

        vel_r = vel_x / self.r + ang_z * self.b / self.r
        vel_l = vel_x / self.r - ang_z * self.b / self.r
    
        # Enviar velocidades al puerto serial
        command = f"RM/{vel_r}/{vel_l}/\r"
        self.serial_port.write(command.encode("ASCII"))
        #rospy.loginfo(f"Sent to serial: {command}\n\r")


    def read_from_serial(self, event=None):
       
        try:
            # Solicitar las velocidades al driver
            self.serial_port.write("VEL/\r".encode("ASCII"))
            #rospy.loginfo("Requesting velocities: VEL/\n\r")
            time.sleep(0.1)  # Pausa para que el driver responda

            # Leer respuesta del driver
            if self.serial_port.in_waiting > 0:
                line = self.serial_port.read_all().decode("ASCII").strip()
                #rospy.loginfo(f"Received from serial: {line}\n\r")

                # Verificar y procesar el formato recibido
                if line.startswith("VEL,"):
                    parts = line.split(',')
                    if len(parts) == 3:
                        vel_r = float(parts[1])
                        vel_l = float(parts[2])

                        # Crear y publicar el mensaje Twist
                        msg = Twist()
                        msg.linear.x = (vel_r + vel_l) * self.r / 2
                        msg.angular.z = (vel_r - vel_l) * self.r / (2*self.b)
                        self.pub_real_vel.publish(msg)
                        #rospy.loginfo(f"Published to /wheel_velocities: linear.x={msg.linear.x:.2f}, angular.z={msg.angular.z:.2f}\n\r")
        except Exception as e:
            rospy.logwarn(f"Error reading from serial: {e}")
            time.sleep(0.5)  # Evitar sobrecarga en caso de error


if __name__ == '__main__':
    try:
        node = WheelVelocityNode()
        rospy.Timer(rospy.Duration(1.0/10.0), node.read_from_serial)

        rospy.spin()
    except rospy.ROSInterruptException:
        pass

