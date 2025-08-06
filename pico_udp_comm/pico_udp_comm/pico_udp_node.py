#!/usr/bin/env python3

import socket
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

class PicoUDPNode(Node):
    def __init__(self):
        super().__init__('pico_udp_node')
        
        # Constants
        self.UDP_PORT = 8888
        self.PICO_IP = "172.20.42.23"
        self.HANDSHAKE_MSG = b"hello"
        self.CONFIRM_MSG = b'\x01'
        
        # Create UDP socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", self.UDP_PORT))
        
        # Create publisher
        self.publisher = self.create_publisher(Bool, 'pico_status', 10)
        
        # Initialize connection
        # self.get_logger().info("Waiting for handshake from Pico...")
        # self.wait_for_pico_handshake()
        # self.send_confirmation()
        
        # Start receiving messages
        self.create_timer(0.01, self.receive_callback)  # 100Hz timer for receiving
    
    def wait_for_pico_handshake(self):
        self.sock.settimeout(5.0)
        while rclpy.ok():
            try:
                data, addr = self.sock.recvfrom(1024)
                if addr[0] == self.PICO_IP and data == self.HANDSHAKE_MSG:
                    self.get_logger().info(f"Received handshake message from Pico: {data}")
                    return
                else:
                    self.get_logger().warning(f"Ignored unexpected message from {addr[0]}: {data}")
            except socket.timeout:
                self.get_logger().info("Timeout waiting for Pico... retrying")
    
    def send_confirmation(self):
        self.get_logger().info("Sending confirmation to Pico...")
        self.sock.sendto(self.CONFIRM_MSG, (self.PICO_IP, self.UDP_PORT))
    
    def receive_callback(self):
        try:
            self.sock.settimeout(0.0)  # Non-blocking
            data, addr = self.sock.recvfrom(1024)
            if addr[0] == self.PICO_IP:
                msg = Bool()
                msg.data = bool(data[0])
                if msg.data:
                    msg.data = True
                else:
                    msg.data = False
                self.publisher.publish(msg)
        except socket.error:
            pass  # No data available
    
    def __del__(self):
        self.sock.close()

def main(args=None):
    rclpy.init(args=args)
    node = PicoUDPNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main() 