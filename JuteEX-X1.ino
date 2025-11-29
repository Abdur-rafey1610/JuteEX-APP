#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h> // Using JsonDocument instead of StaticJsonDocument
#include <TinyGPSPlus.h>
#include <Wire.h> // Required for I2C, though not directly used by components listed, good practice for ESP32
#include <Adafruit_MAX98357.h>
#include <SD.h>
#include <FS.h>
#include "SPI.h" // Required for SD Card
#include "driver/i2s.h"

// ------------------------------------ WiFi and MQTT Settings ------------------------------------
const char* ssid = "MAYABS-2.4G";         // Replace with your WiFi SSID
const char* password = "mayabs123"; // Replace with your WiFi Password
const char* mqtt_server = "74d1bd3176c04fa7a6110231fb1c0373.s1.eu.hivemq.cloud";
const int mqtt_port = 8883; // HiveMQ Cloud uses port 8883 for SSL/TLS
const char* mqtt_username = "RafeyAbdur";
const char* mqtt_password = "Mateenbari123";
const char* mqtt_client_id = "ESP32Client"; // Unique client ID for MQTT
const char* mqtt_publish_topic = "juteex/sensor_data";
const char* mqtt_subscribe_topic = "juteex/control";

// Use a secure WiFi client for TLS connections to MQTT brokers on port 8883
WiFiClientSecure espClient;
PubSubClient client(espClient);
unsigned long lastMsg = 0;
#define MSG_BUFFER_SIZE (500) // Increased buffer size for JSON
char msg[MSG_BUFFER_SIZE];

// ------------------------------------ Pin Definitions ------------------------------------
// BTS7960 Motor Driver
const int MOTOR_RPWM_PIN = 26; // GPIO26 → BTS7960 RPWM
const int MOTOR_LPWM_PIN = 25; // GPIO25 → BTS7960 LPWM
const int MOTOR_REN_PIN = 27;  // GPIO27 → BTS7960 REN
const int MOTOR_LEN_PIN = 14;  // GPIO14 → BTS7960 LEN

// If your motor wiring results in forward/reverse being swapped,
// this variable can be toggled at runtime via MQTT to avoid reflashing.
// Default is 'true' to match the previous attempted inversion. You can
// toggle it by sending { "command": "invert_direction" } to the
// control topic, or set it explicitly with { "command": "set_direction", "invert": true }.
bool invertMotorDirection = true;

// ACS712 Current Sensor
const int CURRENT_SENSOR_PIN = 34; // GPIO34 → ACS712 OUT

// IR Reflective RPM Sensor
const int RPM_SENSOR_PIN = 33; // GPIO33 → IR Sensor OUT

// Reverse Switch
const int REVERSE_SWITCH_PIN = 32; // GPIO32 → Reverse Switch NO

// MAX98357A I2S Digital Audio Amplifier
const int I2S_BCLK_PIN = 18; // GPIO18 → MAX98357A BCLK
const int I2S_LRCLK_PIN = 19; // GPIO19 → MAX98357A LRCLK
const int I2S_DIN_PIN = 22; // GPIO22 → MAX98357A DIN

// Beeper via I2S (output to MAX98357 DIN)
// If you prefer using a separate piezo on a GPIO, keep the old LEDC approach.
const int BEEPER_PIN = 13; // Unused for I2S mode, kept for reference
const int BEEPER_LEDC_CHANNEL = 0; // kept for compatibility (not used)

// I2S settings for tone generation (sent to MAX98357)
const int I2S_SAMPLE_RATE = 22050; // Hz
const i2s_port_t I2S_PORT = I2S_NUM_0;

// SD Card Module (SPI)
const int SD_MOSI_PIN = 23; // GPIO23 → SD MOSI
const int SD_MISO_PIN = 12; // GPIO12 → SD MISO
const int SD_SCK_PIN = 5;  // GPIO5 → SD SCK
const int SD_CS_PIN = 4;   // GPIO4 → SD CS

// Thermistor
const int THERMISTOR_PIN = 35; // GPIO35 → Thermistor voltage divider

// GPS Module (NEO-6M)
// Using Serial2 for GPS
#define GPS_RX_PIN 16 // Connects to GPS TX (e.g., RX2 on ESP32)
#define GPS_TX_PIN 17 // Connects to GPS RX (e.g., TX2 on ESP32)

// ------------------------------------ Global Variables & Objects ------------------------------------
TinyGPSPlus gps;
HardwareSerial GPS_Serial(2); // Use Serial2 for GPS

Adafruit_MAX98357 amp; // I2S amplifier object

// Motor control variables
int motorSpeed = 0; // 0-255 PWM value
bool motorReverse = false;

// Anti-jam constants and state
const float JAM_CURRENT_THRESHOLD = 3.0; // Amps - TUNE THIS VALUE
const unsigned int ANTI_JAM_REVERSE_DURATION = 500; // ms
bool isAntiJamming = false;
unsigned long antiJamStartTime = 0;

// Sensor readings
float currentSensorValue = 0.0;
unsigned long rpmCount = 0;
volatile unsigned long lastRpmInterruptTime = 0;
float temperatureCelsius = 0.0;
double gpsLatitude = 0.0;
double gpsLongitude = 0.0;
unsigned long gpsLastUpdateTime = 0;

// Debounce for Reverse Switch
int reverseSwitchLastState = HIGH; // PULLUP means HIGH is the default (unpressed) state
unsigned long lastDebounceTime = 0;
unsigned long debounceDelay = 50; // 50ms debounce delay

// ------------------------------------ Function Declarations ------------------------------------
void setup_wifi();
void mqtt_callback(char* topic, byte* payload, unsigned int length);
void reconnect_mqtt();
void motor_forward(int speed);
void motor_reverse(int speed);
void motor_stop();
void handle_anti_jam(); // Anti-jam handler
void read_current_sensor();
void read_rpm_sensor();
void rpm_interrupt_handler();
void read_thermistor();
void read_gps();
void play_sound(const char* filename);
void setup_beeper();
void beep_once(unsigned int frequency = 2000, unsigned int durationMs = 150, float amplitude = 0.5);
void beep_count(int count, unsigned int frequency = 2000, unsigned int durationMs = 150, unsigned int gapMs = 150, float amplitude = 0.5);
void i2s_beeper_init();
void i2s_play_tone(unsigned int frequency, unsigned int durationMs, float amplitude = 0.5);
void publish_sensor_data();

// ------------------------------------ Setup ------------------------------------
void setup() {
  Serial.begin(115200);
  delay(100);

  // Initialize motor driver pins
  pinMode(MOTOR_RPWM_PIN, OUTPUT);
  pinMode(MOTOR_LPWM_PIN, OUTPUT);
  pinMode(MOTOR_REN_PIN, OUTPUT);
  pinMode(MOTOR_LEN_PIN, OUTPUT);
  digitalWrite(MOTOR_REN_PIN, HIGH); // Enable motor driver
  digitalWrite(MOTOR_LEN_PIN, HIGH); // Enable motor driver
  motor_stop(); // Ensure motor is stopped initially

  // Initialize current sensor pin (input)
  pinMode(CURRENT_SENSOR_PIN, INPUT);

  // Initialize RPM sensor pin and attach interrupt
  pinMode(RPM_SENSOR_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(RPM_SENSOR_PIN), rpm_interrupt_handler, FALLING);

  // Initialize reverse switch pin
  pinMode(REVERSE_SWITCH_PIN, INPUT_PULLUP);
  reverseSwitchLastState = digitalRead(REVERSE_SWITCH_PIN); // Set initial state

  // Initialize GPS serial
  GPS_Serial.begin(9600, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);

  // Initialize I2S amplifier
  Serial.print("Initializing I2S Amplifier...");
  amp.begin(); // MAX98357A does not return a boolean for begin, typically
  Serial.println("Done.");
  amp.setVolume(1.0); // Set volume (0.0 to 1.0)

  // Initialize SD card
  Serial.print("Initializing SD card...");
  if (!SD.begin(SD_CS_PIN)) {
    Serial.println("Card failed, or not present");
    // Don't halt, continue without SD functionality
  } else {
    Serial.println("Card initialized.");
  }

  // Initialize beeper (I2S-based, outputs to MAX98357)
  setup_beeper();
  // 1 beep to indicate power-on / boot (I2S)
  beep_count(1, 2000, 120, 120, 0.5);

  // Setup WiFi
  setup_wifi();

  // Setup MQTT client with SSL/TLS
  // For HiveMQ Cloud, you typically need to specify a root CA certificate.
  // For basic testing without strict certificate validation (NOT recommended for production):
  // Disable certificate validation in development only. For production, pin the
  // CA certificate with espClient.setCACert(...).
  espClient.setInsecure(); // This disables certificate validation.
  // OR, if you have a CA certificate:
  // espClient.setCACert(YOUR_ROOT_CA_CERT);
  // For this example, we will proceed without explicit cert for simplicity,
  // but be aware of the security implications.
  
  client.setServer(mqtt_server, mqtt_port);
  client.setCallback(mqtt_callback);

  Serial.println("Setup complete.");
}

// ------------------------------------ Main Loop ------------------------------------
void loop() {
  if (!client.connected()) {
    reconnect_mqtt();
  }
  client.loop(); // Handles incoming messages and maintains connection

  read_current_sensor(); // Read current frequently for anti-jam
  handle_anti_jam();     // Handle motor jams

  // Only process normal controls if not in an anti-jam cycle
  if (!isAntiJamming) {
    unsigned long now = millis();
    if (now - lastMsg > 5000) { // Publish sensor data every 5 seconds
      lastMsg = now;
      // Current is already read, so just read other sensors
      read_rpm_sensor();
      read_thermistor();
      read_gps();
      publish_sensor_data();
    }

    // Check reverse switch with debouncing
    int reading = digitalRead(REVERSE_SWITCH_PIN);

    if (reading != reverseSwitchLastState) {
      lastDebounceTime = millis();
    }

    if ((millis() - lastDebounceTime) > debounceDelay) {
      bool switchIsPressed = (reading == LOW);
      if (switchIsPressed != motorReverse) {
        motorReverse = switchIsPressed;
        if (motorReverse) {
          Serial.println("Reverse switch pressed: Motor direction set to REVERSE.");
          motor_reverse(motorSpeed);
        } else {
          Serial.println("Reverse switch released: Motor direction set to FORWARD.");
          motor_forward(motorSpeed);
        }
      }
    }
    
    reverseSwitchLastState = reading;
  }

  // Handle GPS data continuously
  while (GPS_Serial.available() > 0) {
    gps.encode(GPS_Serial.read());
  }
}

// ------------------------------------ WiFi Functions ------------------------------------
void setup_wifi() {
  delay(10);
  Serial.println();
  Serial.print("Connecting to WiFi: ");
  Serial.println(ssid);

  WiFi.begin(ssid, password);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  Serial.println("");
  Serial.println("WiFi connected");
  Serial.print("IP address: ");
  Serial.println(WiFi.localIP());

  // 2 beeps to indicate successful WiFi/network connection
  // short, short: two quick beeps
  beep_count(2);
}

// ------------------------------------ MQTT Functions ------------------------------------
void mqtt_callback(char* topic, byte* payload, unsigned int length) {
  Serial.print("Message arrived [");
  Serial.print(topic);
  Serial.print("] ");
  payload[length] = '\0';
  String messageTemp = String((char*)payload);
  Serial.println(messageTemp);

  // Handle incoming MQTT messages for motor control
  if (String(topic) == mqtt_subscribe_topic) {
    JsonDocument doc;
    DeserializationError error = deserializeJson(doc, messageTemp);

    if (error) {
      Serial.print(F("deserializeJson() failed: "));
      Serial.println(error.f_str());
      return;
    }

    if (doc.containsKey("command")) {
      String command = doc["command"];
      // Allow toggling the inversion at runtime for easier testing
      if (command == "invert_direction") {
        invertMotorDirection = !invertMotorDirection;
        Serial.print("invertMotorDirection toggled to: ");
        Serial.println(invertMotorDirection ? "true" : "false");
        return;
      } else if (command == "set_direction") {
        if (doc.containsKey("invert")) {
          invertMotorDirection = doc["invert"].as<bool>();
          Serial.print("invertMotorDirection set to: ");
          Serial.println(invertMotorDirection ? "true" : "false");
        }
        return;
      }
      if (command == "setSpeed") {
        int speed = doc["speed"].as<int>();
        motorSpeed = constrain(speed, 0, 255);
        Serial.print("Setting motor speed to: ");
        Serial.println(motorSpeed);
        if (motorSpeed == 0) {
          motor_stop();
        } else {
          if (motorReverse) {
            motor_reverse(motorSpeed);
          } else {
            motor_forward(motorSpeed);
          }
        }
      } else if (command == "stop") {
        motorSpeed = 0;
        motor_stop();
        Serial.println("Motor stopped.");
      } else if (command == "forward") {
        motorReverse = false;
        if (motorSpeed == 0) motorSpeed = 100; // Default speed if not set
        motor_forward(motorSpeed);
        Serial.println("Motor set to forward.");
      } else if (command == "reverse") {
        motorReverse = true;
        if (motorSpeed == 0) motorSpeed = 100; // Default speed if not set
        motor_reverse(motorSpeed);
        Serial.println("Motor set to reverse.");
      }
    }
  }
}

void reconnect_mqtt() {
  // Loop until we're reconnected
  while (!client.connected()) {
    Serial.print("Attempting MQTT connection...");
    // Attempt to connect
    if (client.connect(mqtt_client_id, mqtt_username, mqtt_password)) {
      Serial.println("connected");
      // Subscribe
      client.subscribe(mqtt_subscribe_topic);
    } else {
      Serial.print("failed, rc=");
      Serial.print(client.state());
      Serial.println(" try again in 5 seconds");
      // Wait 5 seconds before retrying
      delay(5000);
    }
  }
}

void publish_sensor_data() {
  JsonDocument doc;
  doc["current"] = currentSensorValue;
  doc["rpm"] = rpmCount;
  doc["temperature"] = temperatureCelsius;
  doc["latitude"] = gpsLatitude;
  doc["longitude"] = gpsLongitude;
  doc["timestamp"] = millis(); // Add a timestamp

  int n = serializeJson(doc, msg, MSG_BUFFER_SIZE);
  Serial.print("Publish message: ");
  Serial.println(msg);
  client.publish(mqtt_publish_topic, msg);
  rpmCount = 0; // Reset RPM counter after publishing
}

// ------------------------------------ Motor Control Functions ------------------------------------
void motor_forward(int speed) {
  if (invertMotorDirection) {
    // If inverted, driving LPWM makes logical 'forward'
    analogWrite(MOTOR_RPWM_PIN, 0);
    analogWrite(MOTOR_LPWM_PIN, speed);
  } else {
    analogWrite(MOTOR_RPWM_PIN, speed);
    analogWrite(MOTOR_LPWM_PIN, 0);
  }
  Serial.print("Motor Forward at speed: ");
  Serial.println(speed);
}

void motor_reverse(int speed) {
  if (invertMotorDirection) {
    // If inverted, driving RPWM makes logical 'reverse'
    analogWrite(MOTOR_RPWM_PIN, speed);
    analogWrite(MOTOR_LPWM_PIN, 0);
  } else {
    analogWrite(MOTOR_RPWM_PIN, 0);
    analogWrite(MOTOR_LPWM_PIN, speed);
  }
  Serial.print("Motor Reverse at speed: ");
  Serial.println(speed);
}

void motor_stop() {
  analogWrite(MOTOR_RPWM_PIN, 0);
  analogWrite(MOTOR_LPWM_PIN, 0);
  Serial.println("Motor Stopped.");
}

// ------------------------------------ Anti-Jam Function ------------------------------------
void handle_anti_jam() {
  // This function is called on every loop.
  
  if (isAntiJamming) {
    // If we are in an anti-jam maneuver, check if it's time to stop.
    if (millis() - antiJamStartTime >= ANTI_JAM_REVERSE_DURATION) {
      Serial.println("Anti-jam: Maneuver complete. Stopping motor.");
      isAntiJamming = false;
      motor_stop();
      delay(500); // Pause briefly before allowing motor to be controlled again
    }
    // While in the maneuver, no other logic is needed here.
    // The main loop is blocked from sending other commands.
    return;
  }

  // Condition to trigger anti-jam:
  // 1. Motor is supposed to be moving forward (!motorReverse).
  // 2. Motor has a speed set (motorSpeed > 0).
  // 3. Current reading has exceeded the jam threshold.
  if (!motorReverse && motorSpeed > 0 && currentSensorValue > JAM_CURRENT_THRESHOLD) {
    Serial.println("Jam detected! Current threshold exceeded.");
    Serial.print("Current: "); Serial.print(currentSensorValue);
    Serial.print(" A, Threshold: "); Serial.print(JAM_CURRENT_THRESHOLD); Serial.println(" A");

    isAntiJamming = true;
    antiJamStartTime = millis();
    
    Serial.println("Anti-jam: Reversing motor for a short duration.");
    motor_reverse(motorSpeed); // Use the current speed for the reverse maneuver
  }
}

// ------------------------------------ Sensor Reading Functions ------------------------------------
void read_current_sensor() {
  // ACS712 typically outputs an analog voltage proportional to current
  // For ACS712 5A module, sensitivity is about 185 mV/A. Midpoint is VCC/2 (2.5V for 5V ref)
  // ESP32 ADC reads 0-4095 for 0-3.3V (if default ADC_VREF is 3.3V)
  int rawValue = analogRead(CURRENT_SENSOR_PIN);
  float voltage = rawValue * (3.3 / 4095.0); // Convert raw to voltage (assuming 3.3V ADC reference)

  // Calibrate these values based on your specific sensor and setup
  float offsetVoltage = 1.65; // ~Half of 3.3V (assuming sensor output is centered at 1.65V for 0A)
  float sensitivity = 0.185; // 185 mV/A = 0.185 V/A for 5A module

  currentSensorValue = (voltage - offsetVoltage) / sensitivity;
  Serial.print("Current: ");
  Serial.print(currentSensorValue);
  Serial.println(" A");
}

void rpm_interrupt_handler() {
  // Basic debounce to avoid multiple counts for a single rotation
  unsigned long interruptTime = micros();
  if (interruptTime - lastRpmInterruptTime > 1000) { // 1000 us = 1 ms debounce
    rpmCount++;
    lastRpmInterruptTime = interruptTime;
  }
}

void read_rpm_sensor() {
  // rpmCount is updated by interrupt handler
  // The actual RPM calculation depends on the number of pulses per rotation.
  // For now, we just publish the raw count over a 5-second interval.
  // A more sophisticated approach would involve calculating RPM based on time.
  Serial.print("RPM Count (last 5s): ");
  Serial.println(rpmCount);
}


void read_thermistor() {
  int ThermistorADCValue = analogRead(THERMISTOR_PIN);

  // R1 is the series resistor, e.g., 10k Ohm (10000)
  // Thermistor resistance R_thermistor = R1 * (4095.0 / ThermistorADCValue - 1.0)
  // Assuming a 10k series resistor to 3.3V
  float R1 = 10000; // Value of the series resistor in Ohms
  float R_thermistor = R1 / ((4095.0 / ThermistorADCValue) - 1.0);

  // Steinhart-Hart Equation coefficients (example values for a 10K NTC thermistor)
  // These need to be calibrated for your specific thermistor
  float A = 0.001129148;
  float B = 0.000234125;
  float C = 0.0000000876741;

  float logR = log(R_thermistor);
  float T_kelvin = (1.0 / (A + (B * logR) + (C * logR * logR * logR)));
  temperatureCelsius = T_kelvin - 273.15;

  Serial.print("Temperature: ");
  Serial.print(temperatureCelsius);
  Serial.println(" C");
}

void read_gps() {
  if (gps.location.isUpdated()) {
    gpsLatitude = gps.location.lat();
    gpsLongitude = gps.location.lng();
    gpsLastUpdateTime = millis();

    Serial.print("Latitude: ");
    Serial.print(gpsLatitude, 6);
    Serial.print(" Longitude: ");
    Serial.println(gpsLongitude, 6);
  } else if (millis() - gpsLastUpdateTime > 30000 && gps.charsProcessed() < 10) {
    // If no GPS data for 30 seconds and very few characters processed,
    // indicate a potential GPS issue (e.g., no fix)
    Serial.println("GPS: No data or no fix yet.");
  }
}

// ------------------------------------ Audio Functions ------------------------------------
// This is a placeholder function. Actual audio playback from SD card is complex.
// You would need an audio library (e.g., ESP8266Audio or similar for ESP32)
// to decode and play WAV/MP3 files through the I2S amplifier.
void play_sound(const char* filename) {
  Serial.print("Attempting to play sound: ");
  Serial.println(filename);
  
  // Example: if using an audio library, it would look something like this:
  // audio.connecttoFS(SD, filename);
  // while (audio.isRunning()) {
  //   audio.loop();
  // }
  // For now, just a print statement.
  if (SD.exists(filename)) {
    File audioFile = SD.open(filename);
    if (audioFile) {
      Serial.print("Found ");
      Serial.print(filename);
      Serial.print(", size: ");
      Serial.println(audioFile.size());
      audioFile.close();
      // Here you would integrate with an actual audio playback library
      // which uses the I2S driver set up with Adafruit_MAX98357
      Serial.println("Audio playback is complex and requires a dedicated library for decoding.");
      Serial.println("Please integrate an ESP32 audio library (e.g., ESP8266Audio or ESP32-audioI2S) for actual playback.");
    } else {
      Serial.println("Failed to open file.");
    }
  } else {
    Serial.println("File not found on SD card.");
  }
}

// ------------------------------------ Beeper (I2S -> MAX98357) ------------------------------------
// Generate PCM tones and write them to the I2S peripheral feeding the
// MAX98357 I2S amplifier. This produces tones through the speaker connected
// to the MAX98357 without requiring a separate active buzzer.

void setup_beeper() {
  // Initialize I2S for tone output
  i2s_beeper_init();
}

void i2s_beeper_init() {
  // Install and configure I2S driver for transmission to the MAX98357
  i2s_config_t i2s_config = {
    .mode = (i2s_mode_t)(I2S_MODE_MASTER | I2S_MODE_TX),
    .sample_rate = I2S_SAMPLE_RATE,
    .bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT,
    .channel_format = I2S_CHANNEL_FMT_RIGHT_LEFT,
    .communication_format = (i2s_comm_format_t)(I2S_COMM_FORMAT_I2S | I2S_COMM_FORMAT_I2S_MSB),
    .intr_alloc_flags = 0,
    .dma_buf_count = 4,
    .dma_buf_len = 512,
    .use_apll = false,
    .tx_desc_auto_clear = true
  };

  i2s_driver_install(I2S_PORT, &i2s_config, 0, NULL);

  i2s_pin_config_t pin_config = {
    .bck_io_num = I2S_BCLK_PIN,
    .ws_io_num = I2S_LRCLK_PIN,
    .data_out_num = I2S_DIN_PIN,
    .data_in_num = I2S_PIN_NO_CHANGE
  };
  i2s_set_pin(I2S_PORT, &pin_config);
}

// Play a single tone (blocking) via I2S
void i2s_play_tone(unsigned int frequency, unsigned int durationMs, float amplitude) {
  if (frequency == 0 || durationMs == 0) return;

  const int sampleRate = I2S_SAMPLE_RATE;
  const unsigned long totalSamples = (unsigned long)((uint64_t)sampleRate * durationMs / 1000ULL);
  if (totalSamples == 0) return;

  // Stereo interleaved (L, R) 16-bit signed samples
  size_t frames = totalSamples;
  size_t bufSamples = frames * 2; // left + right
  size_t bufBytes = bufSamples * sizeof(int16_t);

  int16_t* buffer = (int16_t*)malloc(bufBytes);
  if (!buffer) return;

  const double twoPiF = 2.0 * 3.14159265358979323846 * (double)frequency;
  for (size_t n = 0; n < frames; ++n) {
    double t = (double)n / (double)sampleRate;
    double sample = sin(twoPiF * t);
    // clamp amplitude
    double s = sample * amplitude * 0.8; // scale down slightly to avoid clipping
    int16_t val = (int16_t)(s * 32767.0);
    buffer[2 * n + 0] = val; // left
    buffer[2 * n + 1] = val; // right
  }

  size_t bytes_written = 0;
  i2s_write(I2S_PORT, (const char*)buffer, bufBytes, &bytes_written, portMAX_DELAY);

  free(buffer);
}

void beep_once(unsigned int frequency, unsigned int durationMs, float amplitude) {
  i2s_play_tone(frequency, durationMs, amplitude);
  delay(10);
}

void beep_count(int count, unsigned int frequency, unsigned int durationMs, unsigned int gapMs, float amplitude) {
  for (int i = 0; i < count; ++i) {
    i2s_play_tone(frequency, durationMs, amplitude);
    if (i < count - 1) delay(gapMs);
  }
}
