
#include <Arduino.h>
#include <BleMouse.h>
#include <Wire.h>
#include <math.h>

BleMouse bleMouse("ESP32 Air Mouse");

// ================= PIN CONFIGURATION =================

#define LEFT_BUTTON   15
#define RIGHT_BUTTON  2
#define SDA_PIN       13
#define SCL_PIN       14
#define MPU_ADDR      0x68
#define RED_LED       33

// ================= MOUSE SETTINGS ====================

const float SENSITIVITY_X = 400.0f;
const float SENSITIVITY_Y = 400.0f;
const float DEAD_ZONE = 250.0f;
const float ALPHA = 0.45f;

// ================= SHARED MOTION DATA ================

portMUX_TYPE motionMux = portMUX_INITIALIZER_UNLOCKED;

int sharedX = 0;
int sharedY = 0;

void publishMotion(int x, int y) {

  portENTER_CRITICAL(&motionMux);

  sharedX = x;
  sharedY = y;

  portEXIT_CRITICAL(&motionMux);
}

void getMotion(int &x, int &y) {

  portENTER_CRITICAL(&motionMux);

  x = sharedX;
  y = sharedY;

  sharedX = 0;
  sharedY = 0;

  portEXIT_CRITICAL(&motionMux);
}

// ================= MPU6050 FUNCTIONS =================

bool writeRegister(uint8_t reg, uint8_t value) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(value);

  return Wire.endTransmission() == 0;
}

bool readGyro(int16_t &gy, int16_t &gz) {

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x45);

  if (Wire.endTransmission(false) != 0)
    return false;

  if (Wire.requestFrom(
        (uint8_t)MPU_ADDR,
        (uint8_t)4) != 4)
    return false;

  uint8_t data[4];

  for (int i = 0; i < 4; i++) {
    data[i] = Wire.read();
  }

  gy = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  gz = (int16_t)(((uint16_t)data[2] << 8) | data[3]);

  return true;
}

bool initializeMPU() {

  if (!writeRegister(0x6B, 0x01))
    return false;

  vTaskDelay(pdMS_TO_TICKS(100));

  if (!writeRegister(0x1B, 0x00))
    return false;

  if (!writeRegister(0x1A, 0x03))
    return false;

  if (!writeRegister(0x19, 0x04))
    return false;

  return true;
}

// ================= SENSOR TASK =======================

void sensorTask(void *parameter) {

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(20);

  bool ready = false;
  bool calibrated = false;

  float offsetY = 0;
  float offsetZ = 0;

  float filteredY = 0;
  float filteredZ = 0;

  float remainderX = 0;
  float remainderY = 0;

  int32_t sumY = 0;
  int32_t sumZ = 0;

  int samples = 0;
  int failedReads = 0;

  for (;;) {

    if (!ready) {

      publishMotion(0, 0);

      ready = initializeMPU();

      if (!ready) {

        digitalWrite(RED_LED, LOW);
        vTaskDelay(pdMS_TO_TICKS(100));

        digitalWrite(RED_LED, HIGH);
        vTaskDelay(pdMS_TO_TICKS(100));

        continue;
      }

      calibrated = false;

      sumY = 0;
      sumZ = 0;
      samples = 0;
      failedReads = 0;

      filteredY = 0;
      filteredZ = 0;

      remainderX = 0;
      remainderY = 0;

      Serial.println("MPU6050 detected");

      vTaskDelay(pdMS_TO_TICKS(500));
    }

    int16_t gy, gz;

    if (!readGyro(gy, gz)) {

      publishMotion(0, 0);

      failedReads++;

      if (failedReads >= 5) {

        ready = false;
        calibrated = false;

        Serial.println("MPU6050 communication lost");

        vTaskDelay(pdMS_TO_TICKS(500));
      }

      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    failedReads = 0;

    // Calibration
    if (!calibrated) {

      sumY += gy;
      sumZ += gz;
      samples++;

      digitalWrite(
        RED_LED,
        (millis() / 250) % 2
      );

      if (samples >= 200) {

        offsetY = (float)sumY / samples;
        offsetZ = (float)sumZ / samples;

        calibrated = true;

        digitalWrite(RED_LED, LOW);

        Serial.println("Calibration complete");
      }

      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }

    // Remove gyroscope offset
    float correctedY = gy - offsetY;
    float correctedZ = gz - offsetZ;

    // Smooth movement
    filteredY = ALPHA * correctedY
              + (1.0f - ALPHA) * filteredY;

    filteredZ = ALPHA * correctedZ
              + (1.0f - ALPHA) * filteredZ;

    float motionY = filteredY;
    float motionZ = filteredZ;

    // Remove unwanted stationary movement
    if (fabsf(motionY) < DEAD_ZONE) {
      motionY = 0;
      remainderY = 0;
    }

    if (fabsf(motionZ) < DEAD_ZONE) {
      motionZ = 0;
      remainderX = 0;
    }

    // Correct cursor directions
    float cursorX = -motionZ / SENSITIVITY_X
                    + remainderX;

    float cursorY = -motionY / SENSITIVITY_Y
                    + remainderY;

    int x = (int)cursorX;
    int y = (int)cursorY;

    remainderX = cursorX - x;
    remainderY = cursorY - y;

    x = constrain(x, -50, 50);
    y = constrain(y, -50, 50);

    publishMotion(x, y);

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ================= SETUP =============================

void setup() {

  Serial.begin(115200);

  pinMode(4, OUTPUT);
  digitalWrite(4, LOW);

  pinMode(RED_LED, OUTPUT);
  digitalWrite(RED_LED, HIGH);

  pinMode(LEFT_BUTTON, INPUT_PULLUP);
  pinMode(RIGHT_BUTTON, INPUT_PULLUP);

  // Proven Bluetooth implementation
  bleMouse.begin();

  // Independent sensor processing task
  BaseType_t result = xTaskCreatePinnedToCore(
    sensorTask,
    "MPU6050",
    4096,
    NULL,
    1,
    NULL,
    0
  );

  if (result != pdPASS) {
    Serial.println("Sensor task creation failed");
  }
}

// ================= BLUETOOTH MOUSE LOOP ==============

void loop() {

  int moveX, moveY;

  getMotion(moveX, moveY);

  if (bleMouse.isConnected()) {

    // Left button
    if (digitalRead(LEFT_BUTTON) == LOW) {
      bleMouse.press(MOUSE_LEFT);
    } else {
      bleMouse.release(MOUSE_LEFT);
    }

    // Right button
    if (digitalRead(RIGHT_BUTTON) == LOW) {
      bleMouse.press(MOUSE_RIGHT);
    } else {
      bleMouse.release(MOUSE_RIGHT);
    }

    // Send cursor movement
    if (moveX != 0 || moveY != 0) {
      bleMouse.move(moveX, moveY);
    }
  }

  delay(20);
}
