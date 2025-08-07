#include <PicoLCD_I2C.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#define PIN_SDA 0
#define PIN_SCL 1
#define PIN_ADC 26

const char* ssid = "Lab";
const char* ROBOT_IP = "172.20.42.18";  // Robot PC IP

// Set your desired static IP configuration
IPAddress local_IP(172, 20, 42, 23);      // Desired IP
IPAddress gateway(172, 20, 42, 1);         // Your router's IP
IPAddress subnet(255, 255, 255, 0);        // Subnet mask
IPAddress primaryDNS(8, 8, 8, 8);          // Optional: Google DNS
IPAddress secondaryDNS(8, 8, 4, 4);        // Optional

const uint8_t addr = 0x27;
const uint8_t sda = PIN_SDA;
const uint8_t scl = PIN_SCL;
const uint8_t linesize = 20;
const unsigned int localPort = 8888;
const unsigned int remotePort = 8888;

char voltage_msg[6];
float threshold = 0;
int motor_value = 0;
bool notif_buffer = false;
bool handshake_complete = false;

PicoLCD_I2C lcd(0, addr, sda, scl, linesize);
WiFiUDP Udp;

void setup() {
  Serial.begin(9600);
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(PIN_ADC, INPUT);
  lcd.begin();

  lcd.setCursor(0, 0);
  lcd.print("Connecting to");
  lcd.setCursor(0, 1);
  lcd.print("WiFi");

//  WiFi.disconnect();
//  delay(200);
//  WiFi.config(local_IP);
  
  
  
  WiFi.begin(ssid);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("Connected!");
  Serial.println(WiFi.localIP());
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("WiFi Connected");
  delay(1000);

  Udp.begin(localPort);
  lcd.setCursor(0, 1);
//  lcd.print("Sending Handshake");

  // Send initial handshake message
  Udp.beginPacket(ROBOT_IP, remotePort);
  Udp.write("hello", 5);
  Udp.endPacket();

  // Wait for confirmation
  lcd.clear();
//  lcd.print("Waiting for reply...");
  lcd.setCursor(0, 1);
  IPAddress ip = WiFi.localIP(); 
  char ipStr[16];  // Enough to hold "xxx.xxx.xxx.xxx\0"
  snprintf(ipStr, sizeof(ipStr), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);

  // Print IP address on LCD
  lcd.setCursor(0, 1);
  lcd.print(ipStr);
//  unsigned long start = millis();
//  while (!handshake_complete) {
//    int packetSize = Udp.parsePacket();
//    if (packetSize) {
//      char reply[2];
//      Udp.read(reply, 2);
//      if (reply[0] == 1) {
//        handshake_complete = true;
//        lcd.clear();
//        lcd.print("Handshake OK!");
//        Serial.println("Handshake complete");
//        
//      }
//    }
    delay(100);
//  }

//  if (!handshake_complete) {
//    lcd.clear();
//    lcd.print("Handshake FAILED");
////    while (true){
//      
//      
//        Serial.print("IP address: ");
//        Serial.println(ipStr);  
//    
//  }
//    delay(100);
//  // Calculate threshold voltage
//  int count = 0;
//  float total = 0;
//  lcd.clear();
//  lcd.print("Measuring...");
//  while (count < 10) {
//    int sensorValue = analogRead(PIN_ADC);
//    float voltage = sensorValue * (3.33 / 1023.0);
//    total += voltage;
//    count++;
//    delay(100);
//  }
//  threshold = (total / count) * 0.87;
//
//  lcd.clear();
//  lcd.setCursor(0, 0);
//  lcd.print("Threshold:");
//  dtostrf(threshold, 5, 3, voltage_msg);
//  lcd.setCursor(0, 1);
//  lcd.print(voltage_msg);
//  delay(1500);

//Set measurement threshold to 1.0V
  lcd.clear();
  lcd.print("Threshold set to 1.0V");
  threshold = 1.0;
  delay(200);
  lcd.clear();
}

void loop() {
  int sensorValue = analogRead(PIN_ADC);
  float voltage = sensorValue * (3.33 / 1023.0); //3.33 Ref voltage, 1023 = bits

  notif_buffer = voltage >= threshold;
  digitalWrite(LED_BUILTIN, notif_buffer);
  Serial.printf("thresh: %0.3f voltage %0.3f\n",threshold,voltage);
  dtostrf(voltage, 5, 3, voltage_msg);
  lcd.setCursor(0, 0);
  lcd.print("Voltage:");
  lcd.setCursor(9, 0);
  lcd.print(voltage_msg);
  lcd.setCursor(0, 1);
  lcd.print("               "); // clear bar

  if (notif_buffer) motor_value++;
  else motor_value--;

  motor_value = constrain(motor_value, 0, 15);
  lcd.setCursor(0, 1);
  lcd.print("[");
  for (int i = 0; i < 15; i++) {
    lcd.write(i < motor_value ? (char)255 : ' ');
  }
  lcd.print("]");

  // Send notification
  Udp.beginPacket(ROBOT_IP, remotePort);
  Udp.write(notif_buffer);
  Udp.endPacket();
  if(notif_buffer){
    notif_buffer=false;
    Udp.beginPacket(ROBOT_IP, remotePort);
    Udp.write(notif_buffer);
    Udp.endPacket();
    delay(500);//half second buffer
  }


  
}
