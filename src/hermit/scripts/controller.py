#!/usr/bin/python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
import serial
import time
from std_msgs.msg import String
import math 

# yet tested need to be dev on jazzy. 

class JointStateSubscriber(Node):
    def __init__(self):
        super().__init__('joint_state_subscriber')
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10  # QoS profile depth
        )
        self.subscription  # Prevent unused variable warning


        # Open the serial port (adjust parameters accordingly)
        self.serial_port = '/dev/ttyACM0'  # change to your serial device
        self.baud_rate = 115200
        self.ser = None

        try:
            self.ser = serial.Serial(self.serial_port, self.baud_rate)
            self.get_logger().info(f"Serial port {self.serial_port} opened successfully.")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to open serial port: {e}")

        self.get_logger().info("JointStateSubscriber initialized.")

    def __del__(self):
        if self.ser and self.ser.is_open:
            self.ser.close()

    def angle_transform(self, theta_rad):
        deg = math.degrees(theta_rad)
        return int(-deg)

    def joint_dict_mod(self, joint_dict): 
        joint_dict['lf_abd'] -= 8
        joint_dict['lf_knee'] -= 6 
        
        joint_dict['lm_hip'] -= 4
        joint_dict['lm_knee'] -= 16

        joint_dict['lb_abd'] -= 10
        joint_dict['lb_hip'] += 3
        joint_dict['lb_knee'] -= 7

        joint_dict['rb_abd'] += 14
        joint_dict['rb_hip'] -= 10
        joint_dict['rb_knee'] -= 5

        joint_dict['rm_abd'] += 5
        
        joint_dict['rf_abd'] -= 4
        joint_dict['rf_hip'] -= 10
        joint_dict['rf_knee'] -= 5



        # 'lf_abd'  : 
        # 'lf_hip'  : 
        # 'lf_knee' : 
        # 'lm_abd'  : 
        # 'lm_hip'  : 
        # 'lm_knee' : 
        # 'lb_abd'  : 
        # 'lb_hip'  : 
        # 'lb_knee' : 
        # 'rb_abd'  : 
        # 'rb_hip'  : 
        # 'rb_knee' : 
        # 'rm_abd'  : 
        # 'rm_hip'  : 
        # 'rm_knee' : 
        # 'rf_abd'  : 
        # 'rf_hip'  : 
        # 'rf_knee' : 

        return joint_dict

    def joint_state_callback(self, msg):
        # self.get_logger().info(f"Received JointState message")
        joint_dict = {name: self.angle_transform(pos) for name, pos in zip(msg.name, msg.position)}
        joint_dict = self.joint_dict_mod(joint_dict)
        try:
            joint_order = [
            'lf_abd', 'lf_hip', 'lf_knee',
            'lm_abd', 'lm_hip', 'lm_knee',
            'lb_abd', 'lb_hip', 'lb_knee',
            'rb_abd', 'rb_hip', 'rb_knee',
            'rm_abd', 'rm_hip', 'rm_knee',
            'rf_abd', 'rf_hip', 'rf_knee',
            ]
            msg_string = ' '.join(str(joint_dict.get(joint, 0)) for joint in joint_order)
        except KeyError as e:
            self.get_logger().error(f"Missing joint in JointState message: \n{e}")
            return

        self.ser.write(msg_string.encode() + b'\n')
        # print(f"Sent to serial: {msg_string.strip()}")  # Debug print to console
        self.get_logger().info(f"Timestamp: {time.time()}")
        try:
            while self.ser.in_waiting > 0:
                rx_data = self.ser.readline().decode('utf-8', errors='replace').strip()
                if rx_data:
                    self.get_logger().info(f"Received from serial: \n{rx_data}")
        except Exception as e:
            self.get_logger().warn(f"Failed to read RX data: {e}")
        # self.get_logger().info(f"[{time.time()}] Sent: {msg_string.strip()}")


        # try:
        #     joint_dict = {name: self.angle_transform(pos) for name, pos in zip(msg.name, msg.position)}
        #     joint_order = [
        #         'lf_abd', 'lf_hip', 'lf_knee',
        #         'lm_abd', 'lm_hip', 'lm_knee',
        #         'lb_abd', 'lb_hip', 'lb_knee',
        #         'rb_abd', 'rb_hip', 'rb_knee'
        #         'rm_abd', 'rm_hip', 'rm_knee',
        #         'rf_abd', 'rf_hip', 'rf_knee',
        #     ]

        #     msg_string = ' '.join(str(joint_dict.get(joint, 0)) for joint in joint_order)

        #     if self.ser and self.ser.is_open:
        #         self.ser.write((msg_string + '\n').encode())
        #         self.get_logger().info(f"[{time.time()}] Sent: {msg_string}")
        #         self.print_rx_data()  # Optional: read incoming data
        #     else:
        #         self.get_logger().warn("Serial port not open. Skipping send.")
        # except Exception as e:
        #     self.get_logger().error(f"Error processing joint state: {e}")



    # def print_rx_data(self):
    #     try:
    #         while self.ser.in_waiting > 0:
    #             rx_data = self.ser.readline().decode('utf-8', errors='replace').strip()
    #             if rx_data:
    #                 self.get_logger().info(f"[{time.time()}] Received: {rx_data}")
    #     except Exception as e:
    #         self.get_logger().warn(f"Failed to read RX data: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = JointStateSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # Ensure proper shutdown and cleanup
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()