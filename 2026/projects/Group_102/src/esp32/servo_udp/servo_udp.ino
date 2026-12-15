#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP32Servo.h>
#include <math.h>

// Camera tilt servo of the Adaptive Training Assistant.
//
// Receives the angle over UDP as text (e.g. "72.50") from servo_tilt
// (ROS) and moves the servo to it. The angle, its limits and the search
// sweep are decided in ROS (servo_tilt_node.py); this sketch only moves the
// servo. Board: Adafruit Feather ESP32-S3. Servo signal on pin 6, power 5 V
// (USB pin), common GND.
//
// Before uploading: put the Wi-Fi name and password below (and put the
// placeholders back before committing). The IP is printed on the Serial
// Monitor (115200); put it in SERVO_IP in servo_tilt_node.py.

// ==========================================
// 1. SETTINGS
// ==========================================

const char* WIFI_SSID = "WIFI_SSID";          // Your Wi-Fi name.
const char* WIFI_PASSWORD = "WIFI_PASSWORD";  // Your Wi-Fi password.

const int UDP_PORT = 4210;

const int SERVO_PIN = 6;
const int SERVO_MIN_US = 500;   // Pulse width for 0 degrees.
const int SERVO_MAX_US = 2500;  // Pulse width for 180 degrees.

const unsigned long WIFI_RETRY_MS = 5000;  // Check the connection this often.

WiFiUDP udp;
Servo servo;

float lastPrintedAngle = -1.0;
unsigned long lastWifiCheck = 0;


// ==========================================
// 2. WI-FI
// ==========================================

void connectWifi() {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);  // No power saving: angles arrive without delay.
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    Serial.print("Connecting to ");
    Serial.print(WIFI_SSID);
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
    }
    Serial.println();
    Serial.print("Wi-Fi connected. ESP32 IP address: ");
    Serial.println(WiFi.localIP());

    udp.begin(UDP_PORT);
    Serial.print("Listening on UDP port ");
    Serial.println(UDP_PORT);
}

// If the network drops (router restart, weak signal), connect again.
void keepWifi() {
    if (millis() - lastWifiCheck < WIFI_RETRY_MS) {
        return;
    }
    lastWifiCheck = millis();
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("Wi-Fi lost, reconnecting...");
        WiFi.disconnect();
        connectWifi();
    }
}


// ==========================================
// 3. SERVO
// ==========================================

void moveServo(float angle) {
    angle = constrain(angle, 0.0, 180.0);

    // Attached on the first angle, so the servo does not move anywhere
    // before ROS says where.
    if (!servo.attached()) {
        servo.attach(SERVO_PIN, SERVO_MIN_US, SERVO_MAX_US);
    }

    int pulse = SERVO_MIN_US + (int)(angle / 180.0 * (SERVO_MAX_US - SERVO_MIN_US));
    servo.writeMicroseconds(pulse);

    // Print only when the angle changes.
    if (fabs(angle - lastPrintedAngle) >= 0.5) {
        Serial.print("New angle: ");
        Serial.println(angle);
        lastPrintedAngle = angle;
    }
}


// ==========================================
// 4. SETUP AND LOOP
// ==========================================

void setup() {
    Serial.begin(115200);
    servo.setPeriodHertz(50);
    connectWifi();
}

void loop() {
    keepWifi();

    int packetSize = udp.parsePacket();
    if (packetSize > 0) {
        char buffer[32];
        int len = udp.read(buffer, sizeof(buffer) - 1);
        if (len > 0) {
            buffer[len] = '\0';

            // Only accept a clean number, e.g. "72.50".
            char* end;
            float angle = strtof(buffer, &end);
            if (end != buffer && *end == '\0' && isfinite(angle)) {
                moveServo(angle);
            }
        }
    }

    delay(5);
}
