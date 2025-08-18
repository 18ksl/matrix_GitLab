#include <PicoLCD_I2C.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "btstack.h"

#define PIN_SDA 0
#define PIN_SCL 1
#define PIN_ADC 26

const uint8_t addr = 0x27;
const uint8_t sda = PIN_SDA;
const uint8_t scl = PIN_SCL;
const uint8_t linesize = 20;

char voltage_msg[6];
float threshold = 1.0;
int motor_value = 0;
bool notif_buffer = false;

PicoLCD_I2C lcd(0, addr, sda, scl, linesize);

// Bluetooth variables
static uint16_t rfcomm_channel_id;
static uint8_t rfcomm_channel_nr = 1;
static char rfcomm_service_name[] = "PicoW Sensor";
static bool bluetooth_connected = false;

// Bluetooth event handler
static void packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    UNUSED(channel);
    UNUSED(size);

    switch (packet_type) {
        case HCI_EVENT_PACKET:
            switch (hci_event_packet_get_type(packet)) {
                case BTSTACK_EVENT_STATE:
                    if (btstack_event_state_get_state(packet) == HCI_STATE_WORKING) {
                        bd_addr_t local_addr;
                        gap_local_bd_addr(local_addr);
                        printf("BTstack up and running on %s.\n", bd_addr_to_str(local_addr));
                        
                        // Make device discoverable
                        gap_discoverable_control(1);
                        gap_set_class_of_device(0x200404);
                        gap_set_local_name("PicoW-Sensor");
                        
                        lcd.clear();
                        lcd.print("BT: Discoverable");
                    }
                    break;
                    
                case HCI_EVENT_PIN_CODE_REQUEST:
                    printf("Pin code request - using '0000'\n");
                    hci_event_pin_code_request_get_bd_addr(packet, NULL);
                    gap_pin_code_response("0000");
                    break;
                    
                default:
                    break;
            }
            break;
            
        case RFCOMM_DATA_PACKET:
            // Handle incoming data if needed
            break;
            
        default:
            break;
    }
}

// RFCOMM event handler
static void rfcomm_packet_handler(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    switch (packet_type) {
        case HCI_EVENT_PACKET:
            switch (hci_event_packet_get_type(packet)) {
                case RFCOMM_EVENT_INCOMING_CONNECTION:
                    rfcomm_event_incoming_connection_get_bd_addr(packet, NULL);
                    rfcomm_channel_id = rfcomm_event_incoming_connection_get_rfcomm_cid(packet);
                    printf("RFCOMM channel %u requested\n", rfcomm_channel_id);
                    rfcomm_accept_connection(rfcomm_channel_id);
                    break;
                    
                case RFCOMM_EVENT_CHANNEL_OPENED:
                    if (rfcomm_event_channel_opened_get_status(packet)) {
                        printf("RFCOMM channel open failed, status 0x%02x\n", 
                               rfcomm_event_channel_opened_get_status(packet));
                    } else {
                        rfcomm_channel_id = rfcomm_event_channel_opened_get_rfcomm_cid(packet);
                        printf("RFCOMM channel open succeeded. New RFCOMM Channel ID %u\n", rfcomm_channel_id);
                        bluetooth_connected = true;
                        
                        lcd.clear();
                        lcd.print("BT: Connected!");
                        delay(1000);
                    }
                    break;
                    
                case RFCOMM_EVENT_CHANNEL_CLOSED:
                    printf("RFCOMM channel closed\n");
                    rfcomm_channel_id = 0;
                    bluetooth_connected = false;
                    
                    lcd.clear();
                    lcd.print("BT: Disconnected");
                    break;
                    
                default:
                    break;
            }
            break;
            
        default:
            break;
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(LED_BUILTIN, OUTPUT);
    pinMode(PIN_ADC, INPUT);
    
    // Initialize LCD
    lcd.begin();
    lcd.setCursor(0, 0);
    lcd.print("Starting Bluetooth");
    
    // Initialize Bluetooth
    if (cyw43_arch_init()) {
        printf("Failed to initialize cyw43_arch\n");
        lcd.clear();
        lcd.print("BT Init Failed!");
        while(1);
    }
    
    // Initialize BTstack
    l2cap_init();
    rfcomm_init();
    
    // Register packet handlers
    hci_event_callback_registration.callback = &packet_handler;
    hci_add_event_handler(&hci_event_callback_registration);
    
    rfcomm_register_service(rfcomm_packet_handler, rfcomm_channel_nr, 0xffff);
    
    // Turn on Bluetooth
    hci_power_control(HCI_POWER_ON);
    
    lcd.clear();
    lcd.print("Threshold: 1.0V");
    delay(1000);
    lcd.clear();
}

void loop() {
    // Read sensor
    int sensorValue = analogRead(PIN_ADC);
    float voltage = sensorValue * (3.33 / 1023.0);
    
    notif_buffer = voltage >= threshold;
    digitalWrite(LED_BUILTIN, notif_buffer);
    
    Serial.printf("thresh: %0.3f voltage %0.3f connected: %d\n", threshold, voltage, bluetooth_connected);
    
    // Update LCD display
    dtostrf(voltage, 5, 3, voltage_msg);
    lcd.setCursor(0, 0);
    lcd.print("Voltage:");
    lcd.setCursor(9, 0);
    lcd.print(voltage_msg);
    lcd.setCursor(0, 1);
    lcd.print("               "); // clear bar
    
    // Update motor value visualization
    if (notif_buffer) motor_value++;
    else motor_value--;
    
    motor_value = constrain(motor_value, 0, 15);
    lcd.setCursor(0, 1);
    lcd.print("[");
    for (int i = 0; i < 15; i++) {
        lcd.write(i < motor_value ? (char)255 : ' ');
    }
    lcd.print("]");
    
    // Send boolean via Bluetooth if connected
    if (bluetooth_connected && rfcomm_channel_id) {
        uint8_t data = notif_buffer ? 1 : 0;
        rfcomm_send(rfcomm_channel_id, &data, 1);
        
        if (notif_buffer) {
            delay(500); // Half second buffer like your original code
        }
    }
    
    // Process Bluetooth events
    btstack_run_loop_execute_once();
    
    delay(100);
}
