# PiCockpit.com - Optimized Version
import bluetooth
import struct
import time
from machine import Pin, ADC, SoftI2C
from ble_advertising import advertising_payload
from micropython import const
from pico_i2c_lcd import I2cLcd

# BLE Constants
_IRQ_CENTRAL_CONNECT = const(1)
_IRQ_CENTRAL_DISCONNECT = const(2)
_IRQ_GATTS_WRITE = const(3)
_FLAG_READ = const(0x0002)
_FLAG_WRITE_NO_RESPONSE = const(0x0004)
_FLAG_WRITE = const(0x0008)
_FLAG_NOTIFY = const(0x0010)

_UART_UUID = bluetooth.UUID("6E400001-B5A3-F393-E0A9-E50E24DCCA9E")
_UART_TX = (
    bluetooth.UUID("6E400003-B5A3-F393-E0A9-E50E24DCCA9E"),
    _FLAG_READ | _FLAG_NOTIFY,
)
_UART_RX = (
    bluetooth.UUID("6E400002-B5A3-F393-E0A9-E50E24DCCA9E"),
    _FLAG_WRITE | _FLAG_WRITE_NO_RESPONSE,
)
_UART_SERVICE = (
    _UART_UUID,
    (_UART_TX, _UART_RX),
)

# LCD Configuration
I2C_ADDR = 0x27
I2C_NUM_ROWS = 2
I2C_NUM_COLS = 16

class BLESimplePeripheral:
    def __init__(self, ble, name="pico"):
        self._ble = ble
        self._ble.active(True)
        self._ble.irq(self._irq)
        ((self._handle_tx, self._handle_rx),) = self._ble.gatts_register_services((_UART_SERVICE,))
        self._connections = set()
        self._write_callback = None
        self._payload = advertising_payload(name=name, services=[_UART_UUID])
        self._advertise()
        
    def _irq(self, event, data):
        if event == _IRQ_CENTRAL_CONNECT:
            conn_handle, _, _ = data
            print("New connection", conn_handle)
            self._connections.add(conn_handle)
        elif event == _IRQ_CENTRAL_DISCONNECT:
            conn_handle, _, _ = data
            print("Disconnected", conn_handle)
            self._connections.remove(conn_handle)
            self._advertise()
        elif event == _IRQ_GATTS_WRITE:
            conn_handle, value_handle = data
            value = self._ble.gatts_read(value_handle)
            if value_handle == self._handle_rx and self._write_callback:
                self._write_callback(value)
                
    def send(self, data):
        for conn_handle in self._connections:
            self._ble.gatts_notify(conn_handle, self._handle_tx, data)
            
    def is_connected(self):
        return len(self._connections) > 0
        
    def _advertise(self, interval_us=250000):
        print("Starting advertising")
        self._ble.gap_advertise(interval_us, adv_data=self._payload)
        
    def on_write(self, callback):
        self._write_callback = callback

class FastLCD:
    """Optimized LCD wrapper with minimal updates"""
    def __init__(self, lcd):
        self.lcd = lcd
        self.line0_cache = ""
        self.line1_cache = ""
        self.lcd.clear()
        
    def update_line(self, line, text):
        """Only update LCD if text has changed"""
        # Pad text to full width to overwrite old content
        #text = text.ljust(I2C_NUM_COLS)[:I2C_NUM_COLS]
        text=f"{text:<10}" 
        if line == 0 and text != self.line0_cache:
            self.lcd.move_to(0, 0)
            self.lcd.putstr(text)
            self.line0_cache = text
        elif line == 1 and text != self.line1_cache:
            self.lcd.move_to(0, 1)
            self.lcd.putstr(text)
            self.line1_cache = text

def format_voltage(voltage):
    """Fast voltage formatting without excessive precision"""
    return "  {:.3f}V".format(voltage)

def main():
    # Hardware initialization
    led_onboard = Pin("LED", Pin.OUT)
    PIN_ADC = 26
    adc = ADC(Pin(PIN_ADC))
    
    # BLE initialization
    ble = bluetooth.BLE()
    p = BLESimplePeripheral(ble)
    
    # LCD initialization with optimized I2C speed
    i2c = SoftI2C(sda=Pin(0), scl=Pin(1), freq=100000)  # Reduced from 10MHz for stability
    lcd_raw = I2cLcd(i2c, I2C_ADDR, I2C_NUM_ROWS, I2C_NUM_COLS)
    lcd = FastLCD(lcd_raw)
    
    # Disable RX callback for max performance
    # p.on_write(lambda v: None)
    
    led_onboard.off()
    
    # State tracking for minimal updates
    
    # Pre-calculated constants
    voltage_scale = 3.33 / 65535
    voltage_threshold = 1.0
    
    # Loop counter for periodic full updates
    loop_count = 0
    FULL_UPDATE_INTERVAL = 100  # Full LCD update every 100 loops
    
    print("Starting optimized main loop")
    
    while True:
        current_connected = p.is_connected()
        
        # Read and scale voltage once
        voltage_raw = adc.read_u16()
        voltage = voltage_raw * voltage_scale
        
        # Update connection status only when changed
        if current_connected:
            lcd.update_line(0, "SYS: Connected")
        else:
            lcd.update_line(0, "SYS: Waiting  ")
        
        # Update voltage display only when significantly changed
        if voltage >= voltage_threshold or loop_count % FULL_UPDATE_INTERVAL == 0:
            voltage_str = "V: " + format_voltage(voltage)
            lcd.update_line(1, voltage_str)               
        
        # BLE transmission and LED control
        if current_connected:
            if voltage >= voltage_threshold:
                p.send(b'\x01')
                led_onboard.on()
            else:
                p.send(b'\x00')
                led_onboard.off()
        
        loop_count += 1
        if loop_count >= 1000:  # Prevent overflow
            loop_count = 0
        
        # Minimal delay - tune this based on your needs
        # time.sleep_ms(10)  # Much faster than original 50ms

if __name__ == "__main__":
    main()

