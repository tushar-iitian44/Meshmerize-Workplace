#include <Wire.h>
#include <MPU6050_light.h>
#include <stdint.h>
#include<math.h>
MPU6050 mpu(Wire);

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

struct ImuCalibration {
    float accelBiasG;
    float gyroBiasDps;

    float accelStdG;
    float gyroStdDps;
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

const uint16_t TOTAL_CALIBRATION_SAMPLES =
  CALIBRATION_BLOCKS * SAMPLES_PER_BLOCK;

const uint32_t CALIBRATION_PERIOD_US = 10000UL;

// Expected stationary readings for our mounting orientation
const float EXPECTED_AX_AT_REST_G = 0.0f;
const float EXPECTED_GZ_AT_REST_DPS = 0.0f;

float accelForwardCorrectedG = 0.0f;
float gyroZCorrectedDps = 0.0f;

float accelForwardMps2 = 0.0f;
float gyroZRadps = 0.0f;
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

void calibrateIMU(ImuCalibration &cal) {
    float accelBlockMeans[CALIBRATION_BLOCKS] = {};
    float gyroBlockMeans[CALIBRATION_BLOCKS] = {};
    float blockAccelSum = 0.0f;
    float blockGyroSum = 0.0f;
    float meanAx = 0.0f;
    float meanGz = 0.0f;

    float M2Ax = 0.0f;
    float M2Gz = 0.0f;

    uint16_t count = 0;

    mpu.setAccOffsets(0, 0, 0);
    mpu.setGyroOffsets(0, 0, 0);

    Serial.println(F("Starting IMU calibration"));
    Serial.println(F("Keep the robot completely stationary."));
    Serial.println(F("X horizontal, Z upward."));

    delay(200);

    uint32_t previousSampleUs = micros();

    for (uint8_t block = 0;
         block < CALIBRATION_BLOCKS;
         block++) {

        blockAccelSum = 0.0f;
        blockGyroSum = 0.0f;

        for (uint8_t sample = 0;
             sample < SAMPLES_PER_BLOCK;
             sample++) {

            // Wait for the next sampling interval
            while ((uint32_t)(micros() - previousSampleUs)
                   < CALIBRATION_PERIOD_US) {
            }

            previousSampleUs = micros();

            mpu.fetchData();

            float ax = mpu.getAccX();
            float gz = mpu.getGyroZ();

            blockAccelSum += ax;
            blockGyroSum += gz;

            // Update Welford statistics
            count++;

            float deltaAx = ax - meanAx;
            meanAx += deltaAx / count;
            M2Ax += deltaAx * (ax - meanAx);

            float deltaGz = gz - meanGz;
            meanGz += deltaGz / count;
            M2Gz += deltaGz * (gz - meanGz);
        }

        accelBlockMeans[block] =
            blockAccelSum / SAMPLES_PER_BLOCK;

        gyroBlockMeans[block] =
            blockGyroSum / SAMPLES_PER_BLOCK;
    }

    sortAscending(accelBlockMeans, CALIBRATION_BLOCKS);
    sortAscending(gyroBlockMeans, CALIBRATION_BLOCKS);

    float trimmedAccelSum = 0.0f;
    float trimmedGyroSum = 0.0f;

    for (uint8_t i = 1; i < CALIBRATION_BLOCKS - 1; i++) {

        trimmedAccelSum += accelBlockMeans[i];
        trimmedGyroSum += gyroBlockMeans[i];
    }

    // Calculate trimmed means
    float trimmedAccelMean =
        trimmedAccelSum / (CALIBRATION_BLOCKS - 2);

    float trimmedGyroMean =
        trimmedGyroSum / (CALIBRATION_BLOCKS - 2);

    // Calculate final bias values
    cal.accelBiasG =
        trimmedAccelMean - EXPECTED_AX_AT_REST_G;

    cal.gyroBiasDps =
        trimmedGyroMean - EXPECTED_GZ_AT_REST_DPS;
    cal.accelStdG =
        sqrtf(M2Ax / (count - 1));
    cal.gyroStdDps =
        sqrtf(M2Gz / (count - 1));
    cal.sampleCount = count;
    Serial.println();
    Serial.println(F("=== CALIBRATION RESULTS ==="));
    Serial.print(F("Accelerometer bias: "));
    Serial.println(cal.accelBiasG, 6);
    Serial.print(F("Gyroscope bias: "));
    Serial.println(cal.gyroBiasDps, 4);
    Serial.print(F("Accelerometer STD: "));
    Serial.println(cal.accelStdG, 6);
    Serial.print(F("Gyroscope STD: "));
    Serial.println(cal.gyroStdDps, 4);
    Serial.print(F("Samples collected: "));
    Serial.println(cal.sampleCount);
    Serial.println(F("Calibration collection complete."));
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
// ==================================
// STEP 1.2: BIAS CORRECTION
// ==================================

// Remove calibrated biases

accelForwardCorrectedG =
    imuData.ax_g - imuCalibration.accelBiasG;

gyroZCorrectedDps =
    imuData.gz_dps - imuCalibration.gyroBiasDps;


// ==================================
// CONVERT TO SI UNITS
// ==================================

accelForwardMps2 =
    accelForwardCorrectedG * 9.80665f;

gyroZRadps =
    gyroZCorrectedDps * 0.01745329252f;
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
