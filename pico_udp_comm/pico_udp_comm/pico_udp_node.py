#!/usr/bin/env python3
import socket
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool
from bleak import BleakClient, BleakScanner
import asyncio
import threading
import signal
import sys

class PicoUDPNode(Node):
    def __init__(self):
        super().__init__('pico_udp_node')
        
        # Constants
        self.UDP_PORT = 8888
        self.PICO_IP = "172.20.42.23"
        self.HANDSHAKE_MSG = b"hello"
        self.CONFIRM_MSG = b'\x01'
        self.PICO_ADDRESS = "28:CD:C1:13:57:BA"
        self.TX_CHAR_UUID = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"  # TX (notify)
        self.RX_CHAR_UUID = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"  # RX (write)
        
        # BLE connection management
        self.ble_client = None
        self.ble_connected = False
        self.ble_loop = None
        self.shutdown_event = threading.Event()
        
        # Create UDP socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", self.UDP_PORT))
        
        # Create publisher
        self.publisher = self.create_publisher(Bool, 'pico_status', 10)
        
        # Start BLE connection in separate thread
        self.ble_thread = threading.Thread(target=self.start_ble_connection)
        self.ble_thread.daemon = True
        self.ble_thread.start()
        
        # Start receiving UDP messages
        self.create_timer(0.01, self.receive_callback)  # 100Hz timer
    
    def start_ble_connection(self):
        """Run BLE connection in separate thread"""
        self.ble_loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.ble_loop)
        try:
            self.ble_loop.run_until_complete(self.connect_to_pico())
        except asyncio.CancelledError:
            self.get_logger().info("BLE connection cancelled")
        except Exception as e:
            self.get_logger().error(f"BLE thread error: {e}")
        finally:
            self.ble_loop.close()
    
    async def connect_to_pico(self):
        """Connect to Pico via BLE"""
        self.get_logger().info("Scanning for Pico...")
        device = await BleakScanner.find_device_by_address(self.PICO_ADDRESS)
        
        if device:
            self.get_logger().info(f"Found Pico: {device}")
            
            try:
                self.ble_client = BleakClient(device)
                await self.ble_client.connect()
                self.ble_connected = True
                self.get_logger().info("Connected to Pico via BLE")
                
                # Subscribe to notifications from TX characteristic
                await self.ble_client.start_notify(self.TX_CHAR_UUID, self.ble_notification_handler)
                
                # Optional: Send something to the Pico
                # await self.ble_client.write_gatt_char(self.RX_CHAR_UUID, b"Hello from ROS2!")
                
                # Keep connection alive until shutdown
                while not self.shutdown_event.is_set():
                    await asyncio.sleep(0.1)
                    
            except Exception as e:
                self.get_logger().error(f"BLE connection error: {e}")
            finally:
                await self.disconnect_ble()
        else:
            self.get_logger().error("Failed to find Pico")
    
    async def disconnect_ble(self):
        """Properly disconnect from BLE device"""
        if self.ble_client and self.ble_connected:
            try:
                self.get_logger().info("Disconnecting from Pico...")
                
                # Stop notifications first
                try:
                    await self.ble_client.stop_notify(self.TX_CHAR_UUID)
                except Exception as e:
                    self.get_logger().warning(f"Error stopping notifications: {e}")
                
                # Disconnect from device
                await self.ble_client.disconnect()
                self.ble_connected = False
                self.get_logger().info("Successfully disconnected from Pico")
                
            except Exception as e:
                self.get_logger().error(f"Error during BLE disconnection: {e}")
    
    def ble_notification_handler(self, sender, data):
        """Handle BLE notifications"""
        #self.get_logger().info(f"Received BLE data: {data}")
        # Process the data as needed
        msg = Bool()
        msg.data = bool(data[0]) if len(data) > 0 else False
        self.publisher.publish(msg)
    
    def receive_callback(self):
        """Handle UDP messages"""
        try:
            self.sock.settimeout(0.0)  # Non-blocking
            data, addr = self.sock.recvfrom(1024)
            if addr[0] == self.PICO_IP:
                msg = Bool()
                msg.data = bool(data[0]) if len(data) > 0 else False
                self.publisher.publish(msg)
                if msg.data:
                    self.get_logger().info(f"Received UDP: {data}")
        except socket.error:
            pass  # No data available
    
    def shutdown(self):
        """Clean shutdown of all connections"""
        # self.get_logger().info("Shutting down node...")
        
        # Signal BLE thread to stop
        self.shutdown_event.set()
        
        # Wait for BLE thread to finish (with timeout)
        if self.ble_thread and self.ble_thread.is_alive():
            self.ble_thread.join(timeout=5.0)
            if self.ble_thread.is_alive():
                self.get_logger().warning("BLE thread did not shut down gracefully")
        
        # Close UDP socket
        if hasattr(self, 'sock'):
            self.sock.close()
        
        # self.get_logger().info("Node shutdown complete")
    
    def __del__(self):
        self.shutdown()

def signal_handler(signum, frame, node):
    """Handle Ctrl+C signal"""
    print(f"\nReceived signal {signum}, shutting down gracefully...")
    if node:
        node.shutdown()
    rclpy.shutdown()
    sys.exit(0)

def main(args=None):
    rclpy.init(args=args)
    node = PicoUDPNode()
    
    # Set up signal handler for graceful shutdown
    signal.signal(signal.SIGINT, lambda signum, frame: signal_handler(signum, frame, node))
    signal.signal(signal.SIGTERM, lambda signum, frame: signal_handler(signum, frame, node))
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()