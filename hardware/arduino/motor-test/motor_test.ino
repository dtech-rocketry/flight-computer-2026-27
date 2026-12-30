
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>

// T-Beam Supreme OLED
#define OLED_SDA 17
#define OLED_SCL 18
#define OLED_ADDR 0x3C

Adafruit_SH1106G display(128, 64, &Wire, -1);

// DRV8838 wiring
#define MOTOR_EN    38
#define MOTOR_PH    39
#define MOTOR_SLEEP 21

#define MOTOR_SPEED 160   // 0-255, approximately 63%

bool motorRunning = false;
bool motorReverse = false;
uint32_t motorStart = 0;
const uint32_t MOTOR_TIMEOUT = 1500;

String command;

void updateDisplay(const char* status) {
  display.clearDisplay();
  display.setTextColor(SH110X_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println("T-BEAM MOTOR TEST");
  display.drawLine(0, 11, 127, 11, SH110X_WHITE);

  display.setCursor(0, 18);
  display.print("Driver: DRV8838");

  display.setCursor(0, 30);
  display.print("Motor: ");
  display.println(status);

  display.setCursor(0, 43);
  display.print("EN: ");
  display.print(MOTOR_EN);
  display.print(" PH: ");
  display.println(MOTOR_PH);

  display.setCursor(0, 55);
  display.print("5V MOTOR SUPPLY");

  display.display();
}

void stopMotor() {
  analogWrite(MOTOR_EN, 0);
  motorRunning = false;
  updateDisplay("STOPPED");
  Serial.println("Motor stopped.");
}

void runMotor(bool reverse) {
  motorReverse = reverse;

  digitalWrite(MOTOR_SLEEP, HIGH);
  digitalWrite(MOTOR_PH, reverse ? HIGH : LOW);

  analogWrite(MOTOR_EN, MOTOR_SPEED);

  motorRunning = true;
  motorStart = millis();

  if (reverse) {
    updateDisplay("REVERSE");
    Serial.println("Motor running REVERSE");
  } else {
    updateDisplay("FORWARD");
    Serial.println("Motor running FORWARD");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  // Keep motor disabled during initialization
  pinMode(MOTOR_EN, OUTPUT);
  pinMode(MOTOR_PH, OUTPUT);
  pinMode(MOTOR_SLEEP, OUTPUT);

  digitalWrite(MOTOR_EN, LOW);
  digitalWrite(MOTOR_PH, LOW);
  digitalWrite(MOTOR_SLEEP, LOW);

  // ESP32 Arduino core 4.x PWM configuration
  analogWriteResolution(MOTOR_EN, 8);

  // Initialize OLED
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(100000);

  if (!display.begin(OLED_ADDR, true)) {
    Serial.println("OLED NOT FOUND at 0x3C");
  } else {
    display.clearDisplay();
    display.display();
    updateDisplay("STOPPED");
    Serial.println("OLED initialized.");
  }

  // Wake motor driver, but leave motor stopped
  digitalWrite(MOTOR_SLEEP, HIGH);
  analogWrite(MOTOR_EN, 0);

  Serial.println();
  Serial.println("=== DRV8838 MOTOR TEST ===");
  Serial.println("Commands:");
  Serial.println("fwd  - forward");
  Serial.println("rev  - reverse");
  Serial.println("stop - stop motor");
  Serial.println("status - show status");
  Serial.println("=========================");
}

void loop() {
  // Read serial commands
  while (Serial.available()) {
    char c = Serial.read();

    if (c == '\n' || c == '\r') {
      command.trim();
      command.toLowerCase();

      if (command == "fwd") {
        runMotor(false);
      }
      else if (command == "rev") {
        runMotor(true);
      }
      else if (command == "stop") {
        stopMotor();
      }
      else if (command == "status") {
        Serial.println(motorRunning ? "Motor running" : "Motor stopped");
      }

      command = "";
    }
    else if (command.length() < 30) {
      command += c;
    }
  }

  // Automatic safety timeout
  if (motorRunning && millis() - motorStart >= MOTOR_TIMEOUT) {
    stopMotor();
    Serial.println("Safety timeout reached.");
  }
}
