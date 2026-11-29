#include <Wire.h>
#include <MPU6050_light.h>
#include <stdint.h>
#include<math.h>
MPU6050 mpu(Wire);
// Values from IMU
struct ImuSample {
  uint32_t timestampUs;
  float dtSeconds;
  float ax_g;
  float ay_g;
  float az_g;
  float gx_dps;
  float gy_dps;
  float gz_dps;
  float temperatureC;
};

ImuSample imuData;
// Callibrated Values of IMU
struct ImuCalibration {
    float gyroBiasDps[3];
    float accelReferenceG[3];
    float gyroStdDps[3];
    float accelStdG[3];
    float gravityMagnitudeG;
    uint16_t sampleCount;
};
ImuCalibration imuCalibration = {};

bool sampleAvailable = false;
const uint32_t SAMPLE_PERIOD_US = 10000UL; 
const uint32_t PRINT_PERIOD_US = 100000UL; 
uint32_t lastSampleUs = 0;
uint32_t lastPrintUs = 0;

const uint8_t CALIBRATION_BLOCKS = 10;
const uint8_t SAMPLES_PER_BLOCK = 15;

const uint16_t TOTAL_CALIBRATION_SAMPLES =CALIBRATION_BLOCKS * SAMPLES_PER_BLOCK;

const uint32_t CALIBRATION_PERIOD_US = 10000UL;
float gyroCorrectedDps[3] = {0.0f, 0.0f, 0.0f};
float gyroCorrectedRadps[3] = {0.0f, 0.0f, 0.0f};
float accelMeasuredMps2[3] = {0.0f, 0.0f, 0.0f};
// ========================================
// SENSOR TO ROBOT COORDINATE TRANSFORMATION
// ========================================

// PROVISIONAL:
// Assumes sensor +X points robot forward,
// sensor +Y points robot right,
// sensor +Z points robot downward.

const float SENSOR_TO_BODY[3][3] = {
    { 1.0f,  0.0f,  0.0f },
    { 0.0f, -1.0f,  0.0f },
    { 0.0f,  0.0f, -1.0f }
};
// Transformed acceleration in robot coordinates
float accelBodyMps2[3] = {
    0.0f, 0.0f, 0.0f
};
// Transformed angular velocity in robot coordinates
float gyroBodyRadps[3] = {
    0.0f, 0.0f, 0.0f
};
// Initial gravity reference in robot coordinates
float accelReferenceBodyG[3] = {
    0.0f, 0.0f, 0.0f
};
void sortAscending(float values[], uint8_t count) {
    for (uint8_t i = 1; i < count; i++) {
    float key = values[i];
    int16_t j = i - 1;
     while (j >= 0 && values[j] > key) {
      values[j + 1] = values[j];
      j--;
        }
        values[j + 1] = key;
    }
}
void transformSensorToBody(const float sensorVector[3],float bodyVector[3]) {
  for (uint8_t row = 0; row < 3; row++) {
    bodyVector[row] = 0.0f;
    for (uint8_t col = 0; col < 3; col++) {
      bodyVector[row] += SENSOR_TO_BODY[row][col] * sensorVector[col];
        }
  }
}
void calibrateIMU(ImuCalibration &cal) {
// Store the average of each calibration block
    float blockMeans[6][CALIBRATION_BLOCKS] = {};
    // Variables for calculating sensor noise using Welford's method
    float mean[6] = {};
    float M2[6] = {};
    uint16_t sampleCount = 0;
    // Prevent previous library offsets from being applied twice
    mpu.setAccOffsets(0.0f, 0.0f, 0.0f);
    mpu.setGyroOffsets(0.0f, 0.0f, 0.0f);
    // Allow the sensor to settle before calibration
    delay(200);
    uint32_t nextSampleUs = micros();
    // Collect readings in 10 blocks
    for (uint8_t block = 0; block < CALIBRATION_BLOCKS; block++) {
        float blockSum[6] = {};        // Collect 15 readings per block
        for (uint8_t sample = 0; sample < SAMPLES_PER_BLOCK; sample++) {
            nextSampleUs += CALIBRATION_PERIOD_US;
            while ((int32_t)(micros() - nextSampleUs) < 0) {
            }
            mpu.fetchData();
            float readings[6] = {mpu.getAccX(),mpu.getAccY(),mpu.getAccZ(),mpu.getGyroX(),mpu.getGyroY(),mpu.getGyroZ()
            };

            sampleCount++;
            // Update block averages and noise statistics
            for (uint8_t axis = 0; axis < 6; axis++) {
                blockSum[axis] += readings[axis];
                float delta = readings[axis] - mean[axis];
                mean[axis] += delta / sampleCount;
                float delta2 = readings[axis] - mean[axis];
                M2[axis] += delta * delta2;
            }
        }
        // Save the average of this block
        for (uint8_t axis = 0; axis < 6; axis++) {
            blockMeans[axis][block] =blockSum[axis] / (float)SAMPLES_PER_BLOCK;
        }
    }

    // Calculate trimmed averages for all six axes
    for (uint8_t axis = 0; axis < 6; axis++) {
        float sortedMeans[CALIBRATION_BLOCKS];
        for (uint8_t block = 0; block < CALIBRATION_BLOCKS; block++) {
            sortedMeans[block] = blockMeans[axis][block];
        }
        sortAscending(sortedMeans, CALIBRATION_BLOCKS);
        // Discard the lowest and highest block averages
        float trimmedSum = 0.0f;
        for (uint8_t block = 1; block < CALIBRATION_BLOCKS - 1; block++) {
            trimmedSum += sortedMeans[block];
        }
        float trimmedMean =
            trimmedSum / (float)(CALIBRATION_BLOCKS - 2);
        // First three axes are accelerometer; last three are gyroscope
        if (axis < 3) {
            cal.accelReferenceG[axis] = trimmedMean;
        }
        else {
            cal.gyroBiasDps[axis - 3] = trimmedMean;
        }
    }

    // Calculate standard deviation for each axis
    for (uint8_t axis = 0; axis < 3; axis++) {

        float accelVariance = M2[axis] / (float)(sampleCount - 1);
        float gyroVariance = M2[axis + 3] / (float)(sampleCount - 1);

        if (accelVariance < 0.0f) accelVariance = 0.0f;
        if (gyroVariance < 0.0f) gyroVariance = 0.0f;

        cal.accelStdG[axis] = sqrtf(accelVariance);
        cal.gyroStdDps[axis] = sqrtf(gyroVariance);
    }

    // Calculate the magnitude of the captured gravity reference
    cal.gravityMagnitudeG = sqrtf(
        cal.accelReferenceG[0] * cal.accelReferenceG[0] +
        cal.accelReferenceG[1] * cal.accelReferenceG[1] +
        cal.accelReferenceG[2] * cal.accelReferenceG[2]
    );

    cal.sampleCount = sampleCount;

    // Display calibration results
    Serial.println();
    Serial.println(F("===== IMU CALIBRATION RESULTS ====="));

    Serial.println(F("Gyroscope bias (degrees/sec):"));
    Serial.print(F("X: "));
    Serial.println(cal.gyroBiasDps[0], 5);
    Serial.print(F("Y: "));
    Serial.println(cal.gyroBiasDps[1], 5);
    Serial.print(F("Z: "));
    Serial.println(cal.gyroBiasDps[2], 5);

    Serial.println(F("Accelerometer reference (g):"));
    Serial.print(F("X: "));
    Serial.println(cal.accelReferenceG[0], 5);
    Serial.print(F("Y: "));
    Serial.println(cal.accelReferenceG[1], 5);
    Serial.print(F("Z: "));
    Serial.println(cal.accelReferenceG[2], 5);

    Serial.println(F("Gyroscope standard deviation:"));
    for (uint8_t axis = 0; axis < 3; axis++) {
        Serial.println(cal.gyroStdDps[axis], 5);
    }

    Serial.println(F("Accelerometer standard deviation:"));
    for (uint8_t axis = 0; axis < 3; axis++) {
        Serial.println(cal.accelStdG[axis], 5);
    }

    Serial.print(F("Gravity magnitude: "));
    Serial.println(cal.gravityMagnitudeG, 5);

    Serial.print(F("Total samples: "));
    Serial.println(cal.sampleCount);

    Serial.println(F("==================================="));
}


void setup() {

  Serial.begin(115200);
  Wire.begin();
  byte status = mpu.begin(1, 0);

  if (status != 0) {
    Serial.print(F("MPU initialization failed. Status: "));
    Serial.println(status);
    while (true) {
    }
  }
   byte dlpfStatus = mpu.writeData(0x1A, 0x03);

    // Configure sample rate divider
    byte dividerStatus = mpu.writeData(0x19, 9);

    // Check configuration success
    if (dlpfStatus != 0 || dividerStatus != 0) {
        Serial.println(F("MPU configuration failed"));

        while (true) {
        }
    }
  Serial.println(F("MPU6050 initialized successfully"));
  calibrateIMU(imuCalibration);
  // Transform initial gravity reference into robot coordinates
transformSensorToBody(imuCalibration.accelReferenceG,accelReferenceBodyG);
  lastSampleUs = micros();
  lastPrintUs = micros();
}


void loop() {

  uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - lastSampleUs) >= SAMPLE_PERIOD_US) {

    lastSampleUs = nowUs;
    mpu.fetchData();

    uint32_t acquiredUs = micros();

    if (sampleAvailable) {
      imuData.dtSeconds =
        (acquiredUs - imuData.timestampUs) / 1000000.0f;
    }
    else {
      imuData.dtSeconds = 0.0f;
    }

    imuData.timestampUs = acquiredUs;
    imuData.ax_g = mpu.getAccX();
    imuData.ay_g = mpu.getAccY();
    imuData.az_g = mpu.getAccZ();
    imuData.gx_dps = mpu.getGyroX();
    imuData.gy_dps = mpu.getGyroY();
    imuData.gz_dps = mpu.getGyroZ();

    imuData.temperatureC = mpu.getTemp();

// Correct all three gyroscope axes using startup calibration

gyroCorrectedDps[0] =
    imuData.gx_dps - imuCalibration.gyroBiasDps[0];

gyroCorrectedDps[1] =
    imuData.gy_dps - imuCalibration.gyroBiasDps[1];

gyroCorrectedDps[2] =
    imuData.gz_dps - imuCalibration.gyroBiasDps[2];


// Convert gyroscope readings to radians/sec

for (uint8_t i = 0; i < 3; i++) {
    gyroCorrectedRadps[i] =
        gyroCorrectedDps[i] * 0.01745329252f;
}


// Convert accelerometer readings to m/s²

accelMeasuredMps2[0] = imuData.ax_g * 9.80665f;
accelMeasuredMps2[1] = imuData.ay_g * 9.80665f;
accelMeasuredMps2[2] = imuData.az_g * 9.80665f;
// Transform accelerometer into robot coordinates

transformSensorToBody(
    accelMeasuredMps2,
    accelBodyMps2
);
// Transform gyroscope into robot coordinates
transformSensorToBody(
    gyroCorrectedRadps,
    gyroBodyRadps
);
    sampleAvailable = true;
  }

  uint32_t printNowUs = micros();

  if (sampleAvailable &&
      (uint32_t)(printNowUs - lastPrintUs) >= PRINT_PERIOD_US) {

    lastPrintUs = printNowUs;

    Serial.print(F("AX: "));
    Serial.print(imuData.ax_g, 4);
    Serial.print(F("\tAY: "));
    Serial.print(imuData.ay_g, 4);
    Serial.print(F("\tAZ: "));
    Serial.print(imuData.az_g, 4);
    Serial.print(F("\tGX: "));
    Serial.print(imuData.gx_dps, 3);
    Serial.print(F("\tGY: "));
    Serial.print(imuData.gy_dps, 3);
    Serial.print(F("\tGZ: "));
    Serial.print(imuData.gz_dps, 3);
    Serial.print(F("\tDT: "));
    Serial.print(imuData.dtSeconds, 4);
    Serial.print(F("\tTEMP: "));
    Serial.println(imuData.temperatureC, 2);
  }
}
