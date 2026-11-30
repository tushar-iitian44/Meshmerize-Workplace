#include <Wire.h>
#include <MPU6050_light.h>
#include <stdint.h>
#include<math.h>
#include <float.h>
#include <EEPROM.h>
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

// ========================================
// STEP 1.4.1 — MOTION STATE
// ========================================

struct MotionState {

    // Relative rotational motion
    float yawRelativeRad;
    float yawRateRadps;

    // Acceleration in navigation coordinates
    float accelerationNavX;
    float accelerationNavY;

    // Velocity in navigation coordinates
    float velocityNavX;
    float velocityNavY;

    // Velocity in robot body coordinates
    float velocityForward;
    float velocityLeft;
// Velocity at the drive-axle midpoint

    float axleCenterVelocityForward;
    float axleCenterVelocityLeft;
    // Estimated wheel-ground velocities
    float leftWheelGroundVelocity;
    float rightWheelGroundVelocity;

    // Derived wheel angular velocities
    float leftWheelAngularVelocity;
    float rightWheelAngularVelocity;

    // Motion reliability
    bool stationary;
    bool valid;
    bool degraded;
    bool wheelVelocityAvailable;
};


// ========================================
// MOTION ESTIMATOR HISTORY
// ========================================

struct MotionEstimatorHistory {

    // Previous navigation-frame acceleration
    float previousAccelerationNavX;
    float previousAccelerationNavY;

    // Previous yaw rate
    float previousYawRateRadps;

    // History availability
    bool accelerationHistoryAvailable;
    bool yawRateHistoryAvailable;
};


// Global objects
MotionState motionState = {};

MotionEstimatorHistory motionHistory = {};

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
float accelBodyMps2[3] = {0.0f, 0.0f, 0.0f};
// Transformed angular velocity in robot coordinates
float gyroBodyRadps[3] = {0.0f, 0.0f, 0.0f};
// Initial gravity reference in robot coordinates
float accelReferenceBodyG[3] = {0.0f, 0.0f, 0.0f};
// Initial robot orientation estimates

float rollEstimateRad = 0.0f;
float pitchEstimateRad = 0.0f;

bool attitudeInitialized = false;
// ========================================
// ADAPTIVE ATTITUDE ESTIMATOR
// ========================================

const float STANDARD_GRAVITY_MPS2 = 9.80665f;
const float RAD_TO_DEG_F = 57.2957795f;

// Accelerometer confidence parameters
const float ACCEL_NORM_ERROR_LIMIT_G = 0.20f;
const float ACCEL_NORM_EMA_GAIN = 0.05f;
const float ACCEL_DEVIATION_EMA_GAIN = 0.05f;
const float ACCEL_DEVIATION_LIMIT_G = 0.03f;

// Gyroscope confidence parameters
const float GYRO_SATURATION_START_DPS = 400.0f;
const float GYRO_SATURATION_LIMIT_DPS = 495.0f;

// Base gyroscope weights
const float ALPHA_MOVING_GYRO_WEIGHT = 0.98f;
const float ALPHA_STATIONARY_GYRO_WEIGHT = 0.90f;

// Alpha transition smoothing
const float ALPHA_SMOOTHING = 0.15f;

// Dynamic estimator values
float alphaCurrent = 0.98f;

float accelerometerConfidence = 1.0f;
float gyroscopeConfidence = 1.0f;

bool stationaryConfirmed = false;
bool highDynamicMotionHint = false;

bool attitudeEstimateDegraded = false;

// ========================================
// STATIONARY VERIFICATION
// ========================================

const uint16_t STATIONARY_VERIFY_SAMPLES = 50;

struct StationaryVerifier {
    bool active;
    uint16_t sampleCount;
    float gyroMean[3];
    float gyroM2[3];
    float accelMeanG[3];
    float accelM2G[3];
};
// Expected stationary gravity magnitude from calibration
float expectedGravityMagnitudeG = 1.0f;

// Estimated gravity contribution in robot coordinates
float gravityBodyMps2[3] = {0.0f, 0.0f, 0.0f};

// Gravity-compensated linear acceleration
float linearAccelBodyMps2[3] = {0.0f, 0.0f, 0.0f};
StationaryVerifier stationaryVerifier = {};

// ========================================
// DIFFERENTIAL DRIVE CONFIGURATION
// ========================================

// Editable mechanical parameters

float wheelTrackWidthM = 0.197f;

float wheelRadiusM = 0.022f;


// IMU position relative to the drive-axle midpoint
// Robot coordinates: X = forward, Y = left

float imuOffsetForwardM = -0.0050f;

float imuOffsetLeftM = -0.0005f;

bool stationaryVerificationComplete = false;
bool stationaryVerificationPassed = false;

// ========================================
// STEP 1.4.6 — DRIFT AND RELIABILITY
// ========================================

// Nominal IMU sample interval: 100 Hz
const float MOTION_NOMINAL_DT_S = 0.010f;

// Provisional residual bias allowances.
// These are engineering assumptions, NOT measured biases.

const float ACCEL_RESIDUAL_BIAS_BOUND_MPS2 = 0.05f;

const float GYRO_RESIDUAL_BIAS_BOUND_RADPS =
    0.0034906585f;  // 0.2 degrees/sec


// Warning thresholds

const float MAX_VELOCITY_UNCERTAINTY_MPS = 0.10f;

const float MAX_HEADING_UNCERTAINTY_RAD =
    0.0872664626f;  // 5 degrees


// Reliability monitoring structure

struct MotionReliability {

    uint32_t lastVelocityAnchorUs;
    uint32_t headingReferenceStartUs;

    bool initialized;
    bool timingValid;

    uint16_t consecutiveTimingFaults;

    float secondsSinceVelocityAnchor;
    float secondsSinceHeadingReference;

    float velocityNoiseSigmaMps;
    float headingNoiseSigmaRad;

    float velocityBiasDriftBudgetMps;
    float headingBiasDriftBudgetRad;

    float velocityUncertaintyEstimateMps;
    float headingUncertaintyEstimateRad;

    bool velocityWarning;
    bool headingWarning;
    bool overallDegraded;
};


// Global reliability object

MotionReliability motionReliability = {};
// ========================================
// MAJOR 2 — IR SENSOR CONFIGURATION
// STEP 2.1 — RAW ACQUISITION
// ========================================

// Physical sensor-to-Arduino pin mapping

#define IR1_PIN A0
#define IR2_PIN A1
#define IR3_PIN A2
#define IR4_PIN A3
#define IR5_PIN A6
#define IR6_PIN A7


// Six raw analog readings (10-bit ADC)

uint16_t irRaw[6] = {0, 0, 0, 0, 0, 0};
// ==========================================
// MAJOR 2 - STEP 2.2
// RANGE-BASED IR CALIBRATION
// ==========================================

const uint8_t IR_SENSOR_COUNT = 6;

// Number of readings collected for each surface
const uint16_t IR_CALIBRATION_SAMPLES = 128;

// Time between consecutive readings
const uint8_t IR_CAPTURE_INTERVAL_MS = 10;

// Minimum gap required between black and white ranges.
// This is a provisional quality threshold.
const uint16_t IR_MIN_RANGE_GAP = 15;

// EEPROM configuration
const int IR_EEPROM_ADDRESS = 0;

const uint16_t IR_EEPROM_MAGIC = 0x4952;
const uint8_t IR_EEPROM_VERSION = 1;


// ==========================================
// CALIBRATION DATA STRUCTURE
// ==========================================

struct IRCalibrationRecord {

    uint16_t magic;
    uint8_t version;

    // Black surface ranges
    uint16_t blackMin[IR_SENSOR_COUNT];
    uint16_t blackMax[IR_SENSOR_COUNT];

    // White surface ranges
    uint16_t whiteMin[IR_SENSOR_COUNT];
    uint16_t whiteMax[IR_SENSOR_COUNT];

    uint16_t checksum;
};


IRCalibrationRecord irCalibration = {};


// Calibration status
bool irCalibrationValid = false;
bool irCalibrationMode = false;

bool irWhiteCaptured = false;
bool irBlackCaptured = false;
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
float clampFloat(float value, float minimum, float maximum) {

    if (value < minimum) return minimum;
    if (value > maximum) return maximum;

    return value;
}


float wrapAngleRad(float angle) {

    const float PI_F = 3.14159265f;
    const float TWO_PI_F = 6.28318530f;

    while (angle > PI_F) {
        angle -= TWO_PI_F;
    }

    while (angle < -PI_F) {
        angle += TWO_PI_F;
    }

    return angle;
}
// ========================================
// STEP 1.4.7 — NUMERIC VALIDATION
// ========================================

bool isFiniteFloat(float value) {

    return (
        value == value &&
        value <= FLT_MAX &&
        value >= -FLT_MAX
    );
}
bool calculateRollPitchFromAccelG(
    const float accelG[3],
    float &roll,
    float &pitch,
    float &magnitude
) {

    float ax = accelG[0];
    float ay = accelG[1];
    float az = accelG[2];

    magnitude = sqrtf(
        ax * ax +
        ay * ay +
        az * az
    );

    if (magnitude < 0.5f || magnitude > 1.5f) {
        return false;
    }

    roll = atan2f(ay, az);

    pitch = atan2f(
        -ax,
        sqrtf(ay * ay + az * az)
    );

    return true;
}


bool initializeAttitudeFromGravity(
    const float gravityBodyG[3]
) {

    float initialRoll;
    float initialPitch;
    float magnitude;

    if (!calculateRollPitchFromAccelG(
            gravityBodyG,
            initialRoll,
            initialPitch,
            magnitude)) {

        return false;
    }

    rollEstimateRad = initialRoll;
    pitchEstimateRad = initialPitch;

    attitudeInitialized = true;

    return true;
}
bool startupCalibrationIsStable(
    const ImuCalibration &cal
) {
    if (cal.sampleCount != TOTAL_CALIBRATION_SAMPLES) {
        return false;
    }

    if (cal.gravityMagnitudeG < 0.85f ||
        cal.gravityMagnitudeG > 1.15f) {
        return false;
    }

    for (uint8_t i = 0; i < 3; i++) {
        if (cal.gyroStdDps[i] > 0.50f) {
            return false;
        }

        if (cal.accelStdG[i] > 0.03f) {
            return false;
        }
    }

    return true;
}
float calculateAccelerometerConfidence(float &magnitudeG) {

    float ax = accelBodyMps2[0] / STANDARD_GRAVITY_MPS2;
    float ay = accelBodyMps2[1] / STANDARD_GRAVITY_MPS2;
    float az = accelBodyMps2[2] / STANDARD_GRAVITY_MPS2;

    magnitudeG = sqrtf(
        ax * ax + ay * ay + az * az
    );

    if (magnitudeG < 0.5f || magnitudeG > 1.5f) {
        return 0.0f;
    }

    // Compare against the measured startup gravity magnitude
    float normError = fabsf(
        magnitudeG - expectedGravityMagnitudeG
    );

    float normConfidence = clampFloat(
        1.0f - normError / ACCEL_NORM_ERROR_LIMIT_G,
        0.0f,
        1.0f
    );

    // Short-term variation tracking
    static bool initialized = false;
    static float magnitudeEma = 1.0f;
    static float deviationEma = 0.0f;

    if (!initialized) {
        magnitudeEma = magnitudeG;
        initialized = true;
    }

    float deviation = fabsf(magnitudeG - magnitudeEma);

    magnitudeEma += ACCEL_NORM_EMA_GAIN *
                    (magnitudeG - magnitudeEma);

    deviationEma += ACCEL_DEVIATION_EMA_GAIN *
                    (deviation - deviationEma);

    float stabilityConfidence = 1.0f /
        (1.0f + deviationEma / ACCEL_DEVIATION_LIMIT_G);

    float confidence = normConfidence * stabilityConfidence;

    if (highDynamicMotionHint) {
        confidence *= 0.20f;
    }

    return clampFloat(confidence, 0.0f, 1.0f);
}
float calculateGyroscopeConfidence(float dtSeconds) {

    if (dtSeconds < 0.001f || dtSeconds > 0.050f) {
        return 0.0f;
    }

    float maximumRate = 0.0f;

    for (uint8_t i = 0; i < 3; i++) {

        float rate = fabsf(gyroCorrectedDps[i]);

        if (rate > maximumRate) {
            maximumRate = rate;
        }
    }

    if (maximumRate <= GYRO_SATURATION_START_DPS) {
        return 1.0f;
    }

    if (maximumRate >= GYRO_SATURATION_LIMIT_DPS) {
        return 0.0f;
    }

    return clampFloat(
        (GYRO_SATURATION_LIMIT_DPS - maximumRate) /
        (GYRO_SATURATION_LIMIT_DPS -
         GYRO_SATURATION_START_DPS),
        0.0f,
        1.0f
    );
}
void updateAttitudeEstimator(float dtSeconds) {

    if (!attitudeInitialized) {
        attitudeEstimateDegraded = true;
        return;
    }

    if (dtSeconds < 0.001f || dtSeconds > 0.050f) {
        attitudeEstimateDegraded = true;
        return;
    }

    // ====================================
    // 1. SENSOR CONFIDENCE
    // ====================================

    float accelMagnitudeG = 0.0f;

    accelerometerConfidence =
        calculateAccelerometerConfidence(accelMagnitudeG);

    gyroscopeConfidence =
        calculateGyroscopeConfidence(dtSeconds);


    // ====================================
    // 2. GYROSCOPE PREDICTION
    // ====================================

    float predictedRoll = rollEstimateRad;
    float predictedPitch = pitchEstimateRad;

    bool gyroUsable = gyroscopeConfidence > 0.01f;

    if (gyroUsable) {

        float p = gyroBodyRadps[0];
        float q = gyroBodyRadps[1];
        float r = gyroBodyRadps[2];

        float sinRoll = sinf(rollEstimateRad);
        float cosRoll = cosf(rollEstimateRad);

        float sinPitch = sinf(pitchEstimateRad);
        float cosPitch = cosf(pitchEstimateRad);

        if (fabsf(cosPitch) > 0.15f) {

            float tanPitch = sinPitch / cosPitch;

            float rollRate =
                p + q * sinRoll * tanPitch
                  + r * cosRoll * tanPitch;

            float pitchRate =
                q * cosRoll - r * sinRoll;

            predictedRoll = wrapAngleRad(
                rollEstimateRad + rollRate * dtSeconds
            );

            predictedPitch = wrapAngleRad(
                pitchEstimateRad + pitchRate * dtSeconds
            );
        }
        else {
            gyroUsable = false;
        }
    }


    // ====================================
    // 3. ACCELEROMETER OBSERVATION
    // ====================================

    float accelG[3] = {
        accelBodyMps2[0] / STANDARD_GRAVITY_MPS2,
        accelBodyMps2[1] / STANDARD_GRAVITY_MPS2,
        accelBodyMps2[2] / STANDARD_GRAVITY_MPS2
    };

    float accelRoll = 0.0f;
    float accelPitch = 0.0f;
    float calculatedMagnitude = 0.0f;

    bool accelUsable = calculateRollPitchFromAccelG(
        accelG,
        accelRoll,
        accelPitch,
        calculatedMagnitude
    );

    accelUsable = accelUsable &&
                  accelerometerConfidence > 0.01f;


    // ====================================
    // 4. DYNAMIC ALPHA
    // ====================================

    if (!gyroUsable && !accelUsable) {

        attitudeEstimateDegraded = true;
        return;
    }

    if (gyroUsable && !accelUsable) {

        alphaCurrent = 1.0f;

        rollEstimateRad = predictedRoll;
        pitchEstimateRad = predictedPitch;
    }

    else if (!gyroUsable && accelUsable) {

        alphaCurrent = 0.0f;

        rollEstimateRad = accelRoll;
        pitchEstimateRad = accelPitch;
    }

    else {

        float gyroBaseWeight =
            stationaryConfirmed
            ? ALPHA_STATIONARY_GYRO_WEIGHT
            : ALPHA_MOVING_GYRO_WEIGHT;

        float gyroScore =
            gyroBaseWeight * gyroscopeConfidence;

        float accelScore =
            (1.0f - gyroBaseWeight) *
            accelerometerConfidence;

        float scoreSum = gyroScore + accelScore;

        float alphaTarget = gyroScore / scoreSum;

        alphaCurrent += ALPHA_SMOOTHING *
                        (alphaTarget - alphaCurrent);

        alphaCurrent = clampFloat(
            alphaCurrent, 0.0f, 1.0f
        );


        // ====================================
        // 5. COMPLEMENTARY FILTER CORRECTION
        // ====================================

        float rollError = wrapAngleRad(
            accelRoll - predictedRoll
        );

        float pitchError = wrapAngleRad(
            accelPitch - predictedPitch
        );

        rollEstimateRad = wrapAngleRad(
            predictedRoll +
            (1.0f - alphaCurrent) * rollError
        );

        pitchEstimateRad = wrapAngleRad(
            predictedPitch +
            (1.0f - alphaCurrent) * pitchError
        );
    }

    attitudeEstimateDegraded =
        !(gyroUsable && accelUsable);
}
bool requestStationaryVerification(
    bool driveSystemConfirmedStopped
) {

    if (!driveSystemConfirmedStopped ||
        !attitudeInitialized) {
        return false;
    }

    stationaryVerifier.active = true;
    stationaryVerifier.sampleCount = 0;

    for (uint8_t i = 0; i < 3; i++) {

        stationaryVerifier.gyroMean[i] = 0.0f;
        stationaryVerifier.gyroM2[i] = 0.0f;

        stationaryVerifier.accelMeanG[i] = 0.0f;
        stationaryVerifier.accelM2G[i] = 0.0f;
    }

    stationaryVerificationComplete = false;
    stationaryVerificationPassed = false;
    stationaryConfirmed = false;

    highDynamicMotionHint = false;

    return true;
}
void updateStationaryVerification() {

    if (!stationaryVerifier.active) {
        return;
    }

    stationaryVerifier.sampleCount++;

    float n = (float)stationaryVerifier.sampleCount;

    for (uint8_t i = 0; i < 3; i++) {

        // Gyroscope statistics
        float gyroValue = gyroBodyRadps[i];

        float gyroDelta =
            gyroValue - stationaryVerifier.gyroMean[i];

        stationaryVerifier.gyroMean[i] += gyroDelta / n;

        stationaryVerifier.gyroM2[i] +=
            gyroDelta *
            (gyroValue - stationaryVerifier.gyroMean[i]);


        // Accelerometer statistics in g
        float accelValue =
            accelBodyMps2[i] / STANDARD_GRAVITY_MPS2;

        float accelDelta =
            accelValue - stationaryVerifier.accelMeanG[i];

        stationaryVerifier.accelMeanG[i] +=
            accelDelta / n;

        stationaryVerifier.accelM2G[i] +=
            accelDelta *
            (accelValue - stationaryVerifier.accelMeanG[i]);
    }

    if (stationaryVerifier.sampleCount <
        STATIONARY_VERIFY_SAMPLES) {
        return;
    }


    bool passed = true;

    for (uint8_t i = 0; i < 3; i++) {

        float gyroMeanDps =
            fabsf(stationaryVerifier.gyroMean[i]) *
            RAD_TO_DEG_F;

        float gyroStdDps = sqrtf(
            stationaryVerifier.gyroM2[i] / (n - 1.0f)
        ) * RAD_TO_DEG_F;

        float accelStdG = sqrtf(
            stationaryVerifier.accelM2G[i] / (n - 1.0f)
        );

        if (gyroMeanDps > 2.0f ||
            gyroStdDps > 0.50f ||
            accelStdG > 0.03f) {

            passed = false;
        }
    }

    float magnitude = sqrtf(
        stationaryVerifier.accelMeanG[0] *
        stationaryVerifier.accelMeanG[0] +

        stationaryVerifier.accelMeanG[1] *
        stationaryVerifier.accelMeanG[1] +

        stationaryVerifier.accelMeanG[2] *
        stationaryVerifier.accelMeanG[2]
    );

    if (fabsf(magnitude - expectedGravityMagnitudeG) > 0.15f) {
        passed = false;
    }


    if (passed) {

        float newRoll = 0.0f;
        float newPitch = 0.0f;
        float calculatedMagnitude = 0.0f;

        if (calculateRollPitchFromAccelG(
                stationaryVerifier.accelMeanG,
                newRoll,
                newPitch,
                calculatedMagnitude)) {

            rollEstimateRad = newRoll;
            pitchEstimateRad = newPitch;

            stationaryConfirmed = true;

            alphaCurrent = ALPHA_STATIONARY_GYRO_WEIGHT;

            stationaryVerificationPassed = true;
            // Record successful stationary verification
            motionState.stationary = true;
            motionState.valid = true;

            motionState.degraded = attitudeEstimateDegraded;
        }
        else {
            passed = false;
        }
    }

    if (!passed) {
        stationaryConfirmed = false;
    }

    stationaryVerificationComplete = true;
    stationaryVerifier.active = false;
}
void notifyRobotMotionStarted() {

    stationaryConfirmed = false;

    if (stationaryVerifier.active) {

        stationaryVerifier.active = false;

        stationaryVerificationComplete = true;
        stationaryVerificationPassed = false;
    }
}


void setHighDynamicMotionHint(bool active) {

    highDynamicMotionHint = active;
}
void calculateGravityCompensation() {

    float roll = rollEstimateRad;
    float pitch = pitchEstimateRad;

    float sinRoll = sinf(roll);
    float cosRoll = cosf(roll);

    float sinPitch = sinf(pitch);
    float cosPitch = cosf(pitch);

    // Use the measured startup gravity magnitude
    float gravityMagnitude =
        expectedGravityMagnitudeG *
        STANDARD_GRAVITY_MPS2;

    // Gravity contribution in robot coordinates
    gravityBodyMps2[0] =
        -gravityMagnitude * sinPitch;

    gravityBodyMps2[1] =
        gravityMagnitude * sinRoll * cosPitch;

    gravityBodyMps2[2] =
        gravityMagnitude * cosRoll * cosPitch;


    // Remove gravity contribution
    for (uint8_t i = 0; i < 3; i++) {

        linearAccelBodyMps2[i] =
            accelBodyMps2[i] - gravityBodyMps2[i];
    }
}

// ========================================
// STEP 1.4.2 — RELATIVE YAW ESTIMATION
// ========================================

bool updateRelativeYaw(float dtSeconds) {

    // Ensure initial orientation is available
    if (!attitudeInitialized) {
        return false;
    }

    // Validate sampling interval
    if (dtSeconds < 0.001f || dtSeconds > 0.050f) {
        return false;
    }

    // ------------------------------------
    // 1. Read corrected body angular rates
    // ------------------------------------

    float p = gyroBodyRadps[0];
    float q = gyroBodyRadps[1];
    float r = gyroBodyRadps[2];


    // ------------------------------------
    // 2. Obtain current roll and pitch
    // ------------------------------------

    float roll = rollEstimateRad;
    float pitch = pitchEstimateRad;

    float sinRoll = sinf(roll);
    float cosRoll = cosf(roll);
    float cosPitch = cosf(pitch);


    // Avoid Euler-angle singularity
    if (fabsf(cosPitch) < 0.15f) {
        return false;
    }


    // ------------------------------------
    // 3. Calculate yaw angular velocity
    // ------------------------------------

    float yawRate =
        (q * sinRoll + r * cosRoll) / cosPitch;


    // Store angular velocity
    motionState.yawRateRadps = yawRate;


    // ------------------------------------
    // 4. Initialize integration history
    // ------------------------------------

    if (!motionHistory.yawRateHistoryAvailable) {

        motionHistory.previousYawRateRadps = yawRate;

        motionHistory.yawRateHistoryAvailable = true;

        // First sample initializes history;
        // no integration is performed yet.

        return true;
    }


    // ------------------------------------
    // 5. Trapezoidal integration
    // ------------------------------------

    float averageYawRate =
        0.5f *
        (motionHistory.previousYawRateRadps + yawRate);

    float yawChange = averageYawRate * dtSeconds;


    // ------------------------------------
    // 6. Update relative heading
    // ------------------------------------

    motionState.yawRelativeRad = wrapAngleRad(
        motionState.yawRelativeRad + yawChange
    );


    // Save current rate for next iteration
    motionHistory.previousYawRateRadps = yawRate;

    return true;
}

// ========================================
// STEP 1.4.3 — NAVIGATION FRAME ACCELERATION
// ========================================

bool transformAccelerationToNavigationFrame() {

    // Require a valid initial attitude
    if (!attitudeInitialized) {
        return false;
    }

    // Current relative heading
    float yaw = motionState.yawRelativeRad;

    // Trigonometric values
    float cosYaw = cosf(yaw);
    float sinYaw = sinf(yaw);

    // Body-frame linear acceleration
    float axBody = linearAccelBodyMps2[0];
    float ayBody = linearAccelBodyMps2[1];

    // Transform into navigation coordinates
    motionState.accelerationNavX =
        cosYaw * axBody - sinYaw * ayBody;

    motionState.accelerationNavY =
        sinYaw * axBody + cosYaw * ayBody;

    return true;
}

// ========================================
// STEP 1.4.4
// SINGLE INTEGRATION OF ACCELERATION
// ========================================

bool updateVelocityFromAcceleration(float dtSeconds) {

    if (!attitudeInitialized) {

        motionState.valid = false;
        motionState.degraded = true;

        return false;
    }

    // Current navigation-frame acceleration
    float ax = motionState.accelerationNavX;
    float ay = motionState.accelerationNavY;


    // ====================================
    // 1. VERIFIED STATIONARY CONDITION
    // ====================================

    if (stationaryConfirmed) {

        // Zero-velocity update
        motionState.velocityNavX = 0.0f;
        motionState.velocityNavY = 0.0f;

        motionState.velocityForward = 0.0f;
        motionState.velocityLeft = 0.0f;

        // Refresh integration history
        motionHistory.previousAccelerationNavX = ax;
        motionHistory.previousAccelerationNavY = ay;

        motionHistory.accelerationHistoryAvailable = true;

        motionState.stationary = true;
        motionState.valid = true;
        motionState.degraded = attitudeEstimateDegraded;

        return true;
    }


    // ====================================
    // 2. VALIDATE SAMPLING INTERVAL
    // ====================================

    if (dtSeconds < 0.001f || dtSeconds > 0.050f) {

        // Do not integrate across an invalid time gap

        motionHistory.previousAccelerationNavX = ax;
        motionHistory.previousAccelerationNavY = ay;

        motionHistory.accelerationHistoryAvailable = true;

        motionState.valid = false;
        motionState.degraded = true;

        return false;
    }


    // ====================================
    // 3. INITIALIZE ACCELERATION HISTORY
    // ====================================

    if (!motionHistory.accelerationHistoryAvailable) {

        motionHistory.previousAccelerationNavX = ax;
        motionHistory.previousAccelerationNavY = ay;

        motionHistory.accelerationHistoryAvailable = true;

        motionState.valid = true;
        motionState.stationary = false;
        motionState.degraded = attitudeEstimateDegraded;

        return true;
    }


    // ====================================
    // 4. TRAPEZOIDAL INTEGRATION
    // ====================================

    float averageAccelerationX =
        0.5f * (
            motionHistory.previousAccelerationNavX + ax
        );

    float averageAccelerationY =
        0.5f * (
            motionHistory.previousAccelerationNavY + ay
        );


    // Integrate acceleration ONCE to estimate velocity

    motionState.velocityNavX +=
        averageAccelerationX * dtSeconds;

    motionState.velocityNavY +=
        averageAccelerationY * dtSeconds;


    // ====================================
    // 5. UPDATE ACCELERATION HISTORY
    // ====================================

    motionHistory.previousAccelerationNavX = ax;
    motionHistory.previousAccelerationNavY = ay;


    // ====================================
    // 6. NAVIGATION VELOCITY TO BODY VELOCITY
    // ====================================

    float yaw = motionState.yawRelativeRad;

    float cosYaw = cosf(yaw);
    float sinYaw = sinf(yaw);

    motionState.velocityForward =
        cosYaw * motionState.velocityNavX +
        sinYaw * motionState.velocityNavY;

    motionState.velocityLeft =
        -sinYaw * motionState.velocityNavX +
        cosYaw * motionState.velocityNavY;


    // ====================================
    // 7. UPDATE MOTION STATUS
    // ====================================

    motionState.stationary = false;
    motionState.valid = true;
    motionState.degraded = attitudeEstimateDegraded;

    return true;
}

// ========================================
// INITIALIZE MOTION RELIABILITY MONITOR
// ========================================

void initializeMotionReliability() {

    uint32_t nowUs = micros();

    // Initial verified stationary condition
    motionReliability.lastVelocityAnchorUs = nowUs;

    // Initial relative heading reference
    motionReliability.headingReferenceStartUs = nowUs;

    motionReliability.initialized = true;
    motionReliability.timingValid = true;

    motionReliability.consecutiveTimingFaults = 0;

    motionReliability.secondsSinceVelocityAnchor = 0.0f;
    motionReliability.secondsSinceHeadingReference = 0.0f;

    motionReliability.velocityNoiseSigmaMps = 0.0f;
    motionReliability.headingNoiseSigmaRad = 0.0f;

    motionReliability.velocityBiasDriftBudgetMps = 0.0f;
    motionReliability.headingBiasDriftBudgetRad = 0.0f;

    motionReliability.velocityUncertaintyEstimateMps = 0.0f;
    motionReliability.headingUncertaintyEstimateRad = 0.0f;

    motionReliability.velocityWarning = false;
    motionReliability.headingWarning = false;
    motionReliability.overallDegraded = false;
}

// ========================================
// UPDATE MOTION RELIABILITY
// ========================================

void updateMotionReliability(float dtSeconds) {

    if (!motionReliability.initialized) {
        initializeMotionReliability();
        return;
    }

    uint32_t nowUs = micros();


    // ====================================
    // 1. SAMPLING-TIME VALIDATION
    // ====================================

    bool dtValid =
        (dtSeconds >= 0.001f &&
         dtSeconds <= 0.050f);

    motionReliability.timingValid = dtValid;

    if (!dtValid) {

        if (motionReliability.consecutiveTimingFaults < 65535U) {
            motionReliability.consecutiveTimingFaults++;
        }

    }
    else {

        motionReliability.consecutiveTimingFaults = 0;
    }


    // ====================================
    // 2. UPDATE VELOCITY REFERENCE TIME
    // ====================================

    // A confirmed stationary condition continuously
    // maintains a zero-velocity reference.

    if (stationaryConfirmed) {

        motionReliability.lastVelocityAnchorUs = nowUs;
    }


    // Calculate elapsed time since last velocity anchor

    motionReliability.secondsSinceVelocityAnchor =
        (uint32_t)(
            nowUs - motionReliability.lastVelocityAnchorUs
        ) / 1000000.0f;


    // ====================================
    // 3. HEADING REFERENCE AGE
    // ====================================

    // A stationary stop alone does NOT establish
    // an absolute heading reference.

    motionReliability.secondsSinceHeadingReference =
        (uint32_t)(
            nowUs - motionReliability.headingReferenceStartUs
        ) / 1000000.0f;


    // ====================================
    // 4. CALCULATE ACCELEROMETER NOISE
    // ====================================

    float accelNoiseX =
        imuCalibration.accelStdG[0] *
        STANDARD_GRAVITY_MPS2;

    float accelNoiseY =
        imuCalibration.accelStdG[1] *
        STANDARD_GRAVITY_MPS2;

    float accelNoiseZ =
        imuCalibration.accelStdG[2] *
        STANDARD_GRAVITY_MPS2;

    float accelNoise3D = sqrtf(
        accelNoiseX * accelNoiseX +
        accelNoiseY * accelNoiseY +
        accelNoiseZ * accelNoiseZ
    );


    // ====================================
    // 5. CALCULATE GYROSCOPE NOISE
    // ====================================

    const float DEG_TO_RAD_F =
        0.01745329252f;

    float gyroNoiseX =
        imuCalibration.gyroStdDps[0] *
        DEG_TO_RAD_F;

    float gyroNoiseY =
        imuCalibration.gyroStdDps[1] *
        DEG_TO_RAD_F;

    float gyroNoiseZ =
        imuCalibration.gyroStdDps[2] *
        DEG_TO_RAD_F;

    float gyroNoise3D = sqrtf(
        gyroNoiseX * gyroNoiseX +
        gyroNoiseY * gyroNoiseY +
        gyroNoiseZ * gyroNoiseZ
    );


    // ====================================
    // 6. ESTIMATE VELOCITY NOISE CONTRIBUTION
    // ====================================

    float velocityTime =
        motionReliability.secondsSinceVelocityAnchor;

    float velocityNoiseVariance =
        accelNoise3D * accelNoise3D *
        velocityTime * MOTION_NOMINAL_DT_S;

    motionReliability.velocityNoiseSigmaMps =
        sqrtf(velocityNoiseVariance);


    // ====================================
    // 7. ESTIMATE HEADING NOISE CONTRIBUTION
    // ====================================

    float headingTime =
        motionReliability.secondsSinceHeadingReference;

    float headingNoiseVariance =
        gyroNoise3D * gyroNoise3D *
        headingTime * MOTION_NOMINAL_DT_S;

    motionReliability.headingNoiseSigmaRad =
        sqrtf(headingNoiseVariance);


    // ====================================
    // 8. ESTIMATE RESIDUAL BIAS EXPOSURE
    // ====================================

    motionReliability.velocityBiasDriftBudgetMps =
        ACCEL_RESIDUAL_BIAS_BOUND_MPS2 *
        velocityTime;

    motionReliability.headingBiasDriftBudgetRad =
        GYRO_RESIDUAL_BIAS_BOUND_RADPS *
        headingTime;


    // ====================================
    // 9. COMBINE UNCERTAINTY INDICATORS
    // ====================================

    float velocityBias = 
        motionReliability.velocityBiasDriftBudgetMps;

    float headingBias =
        motionReliability.headingBiasDriftBudgetRad;

    motionReliability.velocityUncertaintyEstimateMps =
        sqrtf(
            velocityNoiseVariance +
            velocityBias * velocityBias
        );

    motionReliability.headingUncertaintyEstimateRad =
        sqrtf(
            headingNoiseVariance +
            headingBias * headingBias
        );


    // ====================================
    // 10. STATIONARY VELOCITY RESET
    // ====================================

    if (stationaryConfirmed) {

        motionReliability.velocityNoiseSigmaMps = 0.0f;

        motionReliability.velocityBiasDriftBudgetMps = 0.0f;

        motionReliability.velocityUncertaintyEstimateMps = 0.0f;
    }


    // ====================================
    // 11. RELIABILITY WARNINGS
    // ====================================

    motionReliability.velocityWarning =
        (motionReliability.velocityUncertaintyEstimateMps >
         MAX_VELOCITY_UNCERTAINTY_MPS);

    motionReliability.headingWarning =
        (motionReliability.headingUncertaintyEstimateRad >
         MAX_HEADING_UNCERTAINTY_RAD);


    // ====================================
    // 12. OVERALL RELIABILITY
    // ====================================

    motionReliability.overallDegraded =
        motionReliability.velocityWarning ||
        motionReliability.headingWarning ||
        !motionReliability.timingValid ||
        attitudeEstimateDegraded;

    motionState.degraded =
        motionReliability.overallDegraded;
}

// ========================================
// STEP 1.4.7 — MOTION STATE VALIDATION
// ========================================

bool validateMotionState(
    float dtSeconds,
    bool yawUpdateValid,
    bool accelerationFrameValid,
    bool velocityUpdateValid
) {

    // ====================================
    // 1. BASIC INPUT VALIDATION
    // ====================================

    bool timingValid =
        dtSeconds >= 0.001f &&
        dtSeconds <= 0.050f;

    if (!attitudeInitialized ||
        !timingValid ||
        !yawUpdateValid ||
        !accelerationFrameValid ||
        !velocityUpdateValid) {

        motionState.valid = false;
        motionState.degraded = true;

        return false;
    }


    // ====================================
    // 2. NUMERIC VALIDATION
    // ====================================

    bool numericValuesValid =
        isFiniteFloat(motionState.yawRelativeRad) &&
        isFiniteFloat(motionState.yawRateRadps) &&

        isFiniteFloat(motionState.accelerationNavX) &&
        isFiniteFloat(motionState.accelerationNavY) &&

        isFiniteFloat(motionState.velocityNavX) &&
        isFiniteFloat(motionState.velocityNavY) &&

        isFiniteFloat(motionState.velocityForward) &&
        isFiniteFloat(motionState.velocityLeft) &&

        isFiniteFloat(rollEstimateRad) &&
        isFiniteFloat(pitchEstimateRad) &&

        isFiniteFloat(alphaCurrent) &&
        isFiniteFloat(accelerometerConfidence) &&
        isFiniteFloat(gyroscopeConfidence);


    if (!numericValuesValid) {

        motionState.valid = false;
        motionState.degraded = true;

        return false;
    }


    // ====================================
    // 3. CONFIDENCE RANGE VALIDATION
    // ====================================

    bool confidenceValid =
        alphaCurrent >= 0.0f &&
        alphaCurrent <= 1.0f &&

        accelerometerConfidence >= 0.0f &&
        accelerometerConfidence <= 1.0f &&

        gyroscopeConfidence >= 0.0f &&
        gyroscopeConfidence <= 1.0f;

    if (!confidenceValid) {

        motionState.valid = false;
        motionState.degraded = true;

        return false;
    }


    // ====================================
    // 4. UPDATE MOTION STATUS
    // ====================================

    motionState.stationary = stationaryConfirmed;

    motionState.valid = true;

    motionState.degraded =
        attitudeEstimateDegraded ||
        motionReliability.overallDegraded;

    return true;
}

// ========================================
// DIFFERENTIAL DRIVE WHEEL VELOCITY
// ========================================

bool updateWheelGroundVelocities() {

    // Reset availability until calculations succeed
    motionState.wheelVelocityAvailable = false;


    // ====================================
    // 1. VALIDATE INPUTS
    // ====================================

    if (!motionState.valid) {
        return false;
    }

    if (!isFiniteFloat(motionState.velocityForward) ||
        !isFiniteFloat(motionState.velocityLeft) ||
        !isFiniteFloat(gyroBodyRadps[2])) {

        return false;
    }

    if (!isFiniteFloat(wheelTrackWidthM) ||
        !isFiniteFloat(wheelRadiusM) ||
        !isFiniteFloat(imuOffsetForwardM) ||
        !isFiniteFloat(imuOffsetLeftM)) {

        return false;
    }

    if (wheelTrackWidthM <= 0.0f ||
        wheelRadiusM <= 0.0f) {

        return false;
    }


    // ====================================
    // 2. BODY ANGULAR VELOCITY
    // ====================================

    // Robot is approximately planar.
    // Use body Z angular velocity in the
    // rigid-body lever-arm calculation.

    float omega = gyroBodyRadps[2];


    // ====================================
    // 3. GET IMU-POINT VELOCITY
    // ====================================

    float velocityIMUForward =
        motionState.velocityForward;

    float velocityIMULeft =
        motionState.velocityLeft;


    // ====================================
    // 4. CORRECT IMU LEVER ARM
    // ====================================

    // Convert IMU-point velocity to
    // drive-axle midpoint velocity.

    float velocityCenterForward =
        velocityIMUForward +
        omega * imuOffsetLeftM;

    float velocityCenterLeft =
        velocityIMULeft -
        omega * imuOffsetForwardM;


    motionState.axleCenterVelocityForward =
        velocityCenterForward;

    motionState.axleCenterVelocityLeft =
        velocityCenterLeft;


    // ====================================
    // 5. HANDLE VERIFIED STATIONARY STATE
    // ====================================

    if (stationaryConfirmed) {

        velocityCenterForward = 0.0f;
        velocityCenterLeft = 0.0f;

        motionState.axleCenterVelocityForward = 0.0f;
        motionState.axleCenterVelocityLeft = 0.0f;

        motionState.leftWheelGroundVelocity = 0.0f;
        motionState.rightWheelGroundVelocity = 0.0f;

        motionState.leftWheelAngularVelocity = 0.0f;
        motionState.rightWheelAngularVelocity = 0.0f;

        motionState.wheelVelocityAvailable = true;

        return true;
    }


    // ====================================
    // 6. DIFFERENTIAL DRIVE CALCULATION
    // ====================================

    float halfTrack = wheelTrackWidthM * 0.5f;

    float leftVelocity =
        velocityCenterForward - halfTrack * omega;

    float rightVelocity =
        velocityCenterForward + halfTrack * omega;


    // ====================================
    // 7. CONVERT TO WHEEL ANGULAR VELOCITY
    // ====================================

    float leftAngularVelocity =
        leftVelocity / wheelRadiusM;

    float rightAngularVelocity =
        rightVelocity / wheelRadiusM;


    // ====================================
    // 8. CHECK CALCULATED VALUES
    // ====================================

    if (!isFiniteFloat(leftVelocity) ||
        !isFiniteFloat(rightVelocity) ||
        !isFiniteFloat(leftAngularVelocity) ||
        !isFiniteFloat(rightAngularVelocity)) {

        return false;
    }


    // ====================================
    // 9. STORE FINAL RESULTS
    // ====================================

    motionState.leftWheelGroundVelocity =
        leftVelocity;

    motionState.rightWheelGroundVelocity =
        rightVelocity;

    motionState.leftWheelAngularVelocity =
        leftAngularVelocity;

    motionState.rightWheelAngularVelocity =
        rightAngularVelocity;

    motionState.wheelVelocityAvailable = true;

    return true;
}
// ========================================
// STEP 2.1 — RAW IR ACQUISITION
// ========================================

void acquireIRRaw() {

    irRaw[0] = analogRead(IR1_PIN);

    irRaw[1] = analogRead(IR2_PIN);

    irRaw[2] = analogRead(IR3_PIN);

    irRaw[3] = analogRead(IR4_PIN);

    irRaw[4] = analogRead(IR5_PIN);

    irRaw[5] = analogRead(IR6_PIN);
}

bool irRangesAreSeparated(
    uint16_t blackMin,
    uint16_t blackMax,
    uint16_t whiteMin,
    uint16_t whiteMax
) {

    // Black readings are lower than white readings
    bool blackIsLower =
        ((uint32_t)blackMax + IR_MIN_RANGE_GAP < whiteMin);

    // White readings are lower than black readings
    bool whiteIsLower =
        ((uint32_t)whiteMax + IR_MIN_RANGE_GAP < blackMin);

    return blackIsLower || whiteIsLower;
}
uint16_t calculateIRChecksum(
    const IRCalibrationRecord &record
) {

    uint32_t hash = 2166136261UL;

    hash = (hash ^ record.magic) * 16777619UL;
    hash = (hash ^ record.version) * 16777619UL;

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        hash = (hash ^ record.blackMin[i]) * 16777619UL;
        hash = (hash ^ record.blackMax[i]) * 16777619UL;

        hash = (hash ^ record.whiteMin[i]) * 16777619UL;
        hash = (hash ^ record.whiteMax[i]) * 16777619UL;
    }

    return (uint16_t)(hash ^ (hash >> 16));
}
bool isIRCalibrationValid(
    const IRCalibrationRecord &record
) {

    if (record.magic != IR_EEPROM_MAGIC) {
        return false;
    }

    if (record.version != IR_EEPROM_VERSION) {
        return false;
    }

    if (record.checksum != calculateIRChecksum(record)) {
        return false;
    }

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        if (record.blackMin[i] > 1023 ||
            record.blackMax[i] > 1023 ||
            record.whiteMin[i] > 1023 ||
            record.whiteMax[i] > 1023) {

            return false;
        }

        if (record.blackMin[i] > record.blackMax[i] ||
            record.whiteMin[i] > record.whiteMax[i]) {

            return false;
        }

        if (!irRangesAreSeparated(
                record.blackMin[i],
                record.blackMax[i],
                record.whiteMin[i],
                record.whiteMax[i])) {

            return false;
        }
    }

    return true;
}
void captureIRSurface(
    uint16_t destinationMin[IR_SENSOR_COUNT],
    uint16_t destinationMax[IR_SENSOR_COUNT],
    const __FlashStringHelper *surfaceName
) {

    // Initial values
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        destinationMin[i] = 1023;
        destinationMax[i] = 0;
    }

    Serial.print(F("Capturing "));
    Serial.println(surfaceName);

    Serial.println(
        F("Keep all sensors over this surface and move slowly.")
    );

    for (uint16_t sample = 0;
         sample < IR_CALIBRATION_SAMPLES;
         sample++) {

        // Read all six IR sensors
        acquireIRRaw();

        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

            if (irRaw[i] < destinationMin[i]) {

                destinationMin[i] = irRaw[i];
            }

            if (irRaw[i] > destinationMax[i]) {

                destinationMax[i] = irRaw[i];
            }
        }

        delay(IR_CAPTURE_INTERVAL_MS);
    }

    Serial.print(surfaceName);
    Serial.println(F(" capture completed."));

    // Display captured ranges
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        Serial.print(F("S"));
        Serial.print(i + 1);

        Serial.print(F(" Min: "));
        Serial.print(destinationMin[i]);

        Serial.print(F(" Max: "));
        Serial.println(destinationMax[i]);
    }
}
bool saveIRCalibrationToEEPROM() {

    bool allSensorsValid = true;

    Serial.println();
    Serial.println(F("CHECKING CALIBRATION RANGES"));

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        bool separated = irRangesAreSeparated(
            irCalibration.blackMin[i],
            irCalibration.blackMax[i],
            irCalibration.whiteMin[i],
            irCalibration.whiteMax[i]
        );

        Serial.print(F("S"));
        Serial.print(i + 1);

        Serial.print(F(" | BLACK: "));
        Serial.print(irCalibration.blackMin[i]);
        Serial.print(F("-"));
        Serial.print(irCalibration.blackMax[i]);

        Serial.print(F(" | WHITE: "));
        Serial.print(irCalibration.whiteMin[i]);
        Serial.print(F("-"));
        Serial.print(irCalibration.whiteMax[i]);

        if (!separated) {

            allSensorsValid = false;

            Serial.println(F(" | REJECTED: RANGES OVERLAP"));
        }

        else {

            if (irCalibration.blackMax[i] <
                irCalibration.whiteMin[i]) {

                Serial.println(F(" | BLACK IS LOWER"));
            }

            else {

                Serial.println(F(" | BLACK IS HIGHER"));
            }
        }
    }

    if (!allSensorsValid) {

        Serial.println();
        Serial.println(
            F("CALIBRATION REJECTED.")
        );

        Serial.println(
            F("Repeat W or B with better surface coverage.")
        );

        return false;
    }

    // Prepare record
    irCalibration.magic = IR_EEPROM_MAGIC;
    irCalibration.version = IR_EEPROM_VERSION;

    irCalibration.checksum =
        calculateIRChecksum(irCalibration);

    // Save to EEPROM
    EEPROM.put(IR_EEPROM_ADDRESS, irCalibration);

    // Read back and verify
    IRCalibrationRecord verification;

    EEPROM.get(IR_EEPROM_ADDRESS, verification);

    if (isIRCalibrationValid(verification)) {

        irCalibration = verification;

        irCalibrationValid = true;
        irCalibrationMode = false;

        Serial.println();
        Serial.println(
            F("IR CALIBRATION SAVED SUCCESSFULLY.")
        );

        return true;
    }

    Serial.println(
        F("EEPROM VERIFICATION FAILED.")
    );

    irCalibrationValid = false;

    return false;
}
void loadIRCalibrationFromEEPROM() {

    EEPROM.get(IR_EEPROM_ADDRESS, irCalibration);

    if (isIRCalibrationValid(irCalibration)) {

        irCalibrationValid = true;

        Serial.println(
            F("Valid IR calibration loaded from EEPROM.")
        );
    }

    else {

        irCalibrationValid = false;

        Serial.println(
            F("No valid IR calibration found.")
        );

        Serial.println(
            F("Send C to start calibration.")
        );
    }
}
void handleIRCalibrationSerial() {

    while (Serial.available() > 0) {

        char command = Serial.read();

        // Ignore line endings and spaces
        if (command == '\n' ||
            command == '\r' ||
            command == ' ') {

            continue;
        }

        // Convert lowercase to uppercase
        if (command >= 'a' && command <= 'z') {

            command = command - 'a' + 'A';
        }


        // START CALIBRATION
        if (command == 'C') {

            irCalibrationMode = true;

            irCalibrationValid = false;

            irWhiteCaptured = false;
            irBlackCaptured = false;

            Serial.println();
            Serial.println(F("IR CALIBRATION STARTED"));

            Serial.println(
                F("Place all six sensors over WHITE.")
            );

            Serial.println(
                F("Send W when ready.")
            );
        }


        // CAPTURE WHITE
        else if (command == 'W') {

            if (!irCalibrationMode) {

                Serial.println(
                    F("Send C first.")
                );

                continue;
            }

            captureIRSurface(
                irCalibration.whiteMin,
                irCalibration.whiteMax,
                F("WHITE")
            );

            irWhiteCaptured = true;
            irBlackCaptured = false;

            Serial.println(
                F("Now place all six sensors over BLACK.")
            );

            Serial.println(
                F("Send B when ready.")
            );
        }


        // CAPTURE BLACK
        else if (command == 'B') {

            if (!irCalibrationMode) {

                Serial.println(
                    F("Send C first.")
                );

                continue;
            }

            if (!irWhiteCaptured) {

                Serial.println(
                    F("Capture WHITE first using W.")
                );

                continue;
            }

            captureIRSurface(
                irCalibration.blackMin,
                irCalibration.blackMax,
                F("BLACK")
            );

            irBlackCaptured = true;

            saveIRCalibrationToEEPROM();
        }


        // CANCEL CALIBRATION
        else if (command == 'X') {

            irCalibrationMode = false;

            irWhiteCaptured = false;
            irBlackCaptured = false;

            Serial.println(
                F("Calibration cancelled. Reloading EEPROM.")
            );

            loadIRCalibrationFromEEPROM();
        }
    }
}
void setup() {
  uint32_t setupStartUs = micros();
  Serial.begin(115200);
  loadIRCalibrationFromEEPROM();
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
if (!startupCalibrationIsStable(imuCalibration)) {

    Serial.println(F("Startup calibration rejected"));

    while (true) {
    }
}
expectedGravityMagnitudeG =imuCalibration.gravityMagnitudeG;
Serial.println(F("Startup calibration accepted"));
transformSensorToBody(
    imuCalibration.accelReferenceG,
    accelReferenceBodyG
);


// ========================================
// STEP 4: INITIALIZE INITIAL ORIENTATION
// ========================================

if (!initializeAttitudeFromGravity(
        accelReferenceBodyG)) {

    Serial.println(F("Initial attitude estimation failed"));

    while (true) {
    }
}


// ========================================
// STEP 5: INITIALIZE ESTIMATOR STATE
// ========================================

stationaryConfirmed = true;

alphaCurrent = ALPHA_STATIONARY_GYRO_WEIGHT;
// ========================================
// INITIALIZE RELATIVE YAW
// ========================================

motionState.yawRelativeRad = 0.0f;
motionState.yawRateRadps = 0.0f;

motionHistory.previousYawRateRadps = 0.0f;

motionHistory.yawRateHistoryAvailable = false;
// Initialize drift and reliability monitoring

initializeMotionReliability();
// ========================================
// STEP 6: DISPLAY INITIAL ORIENTATION
// ========================================

Serial.println(F("Initial attitude accepted"));

Serial.print(F("Initial Roll: "));
Serial.println(
    rollEstimateRad * RAD_TO_DEG_F, 3
);

Serial.print(F("Initial Pitch: "));
Serial.println(
    pitchEstimateRad * RAD_TO_DEG_F, 3
);


// ========================================
// STEP 7: INITIALIZE TIMERS
// ========================================

lastSampleUs = micros();
lastPrintUs = micros();
uint32_t setupDurationUs = micros() - setupStartUs;

Serial.print(F("TOTAL STARTUP TIME: "));

Serial.print(
    setupDurationUs / 1000.0f,
    2
);

Serial.println(F(" ms"));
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
    // ========================================
// ACQUIRE SIX IR SENSOR READINGS
// ========================================

    acquireIRRaw();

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
// ========================================
// STEP 1.4.7 — COMPLETE MOTION PIPELINE
// ========================================


// 1. Update orientation
updateAttitudeEstimator(imuData.dtSeconds);


// 2. Update stationary verification
updateStationaryVerification();


// 3. Estimate relative yaw
bool yawValid =
    updateRelativeYaw(imuData.dtSeconds);


// 4. Gravity compensation
calculateGravityCompensation();


// 5. Transform into navigation coordinates
bool accelerationFrameValid =
    transformAccelerationToNavigationFrame();


// 6. Single integration of acceleration
bool velocityValid = false;

if (accelerationFrameValid) {

    velocityValid =
        updateVelocityFromAcceleration(imuData.dtSeconds);
}
else {

    motionState.valid = false;
    motionState.degraded = true;
}


// 7. Monitor drift and reliability
updateMotionReliability(imuData.dtSeconds);


// 8. Validate final motion state
validateMotionState(imuData.dtSeconds,yawValid,accelerationFrameValid,velocityValid);
bool wheelVelocityValid = false;

if (velocityValid) {

    wheelVelocityValid =
        updateWheelGroundVelocities();
}

sampleAvailable = true;
  }
handleIRCalibrationSerial();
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
    Serial.print(F("\tYAW: "));
    // ========================================
// IR SENSOR DIAGNOSTICS
// ========================================

Serial.print(F("IR RAW: "));

for (uint8_t i = 0; i < 6; i++) {

    Serial.print(irRaw[i]);

    if (i < 5) {
        Serial.print(F(", "));
    }
}

Serial.println();
Serial.print(motionState.yawRelativeRad * RAD_TO_DEG_F, 3);

Serial.print(F("\tYAW RATE: "));
Serial.print(motionState.yawRateRadps,4);
Serial.println();
Serial.println(F("===== MOTION STATE ====="));

Serial.print(F("Relative Yaw: "));
Serial.println(motionState.yawRelativeRad * RAD_TO_DEG_F, 3);

Serial.print(F("Yaw Rate: "));
Serial.println(motionState.yawRateRadps, 4);

Serial.print(F("Navigation Velocity X: "));
Serial.println(motionState.velocityNavX, 4);

Serial.print(F("Navigation Velocity Y: "));
Serial.println(motionState.velocityNavY, 4);

Serial.print(F("Forward Velocity: "));
Serial.println(motionState.velocityForward, 4);

Serial.print(F("Lateral Velocity: "));
Serial.println(motionState.velocityLeft, 4);

Serial.print(F("Motion Valid: "));
Serial.println(motionState.valid);

Serial.print(F("Motion Degraded: "));
Serial.println(motionState.degraded);

Serial.print(F("Stationary: "));
Serial.println(motionState.stationary);

Serial.print(F("Wheel Velocity Available: "));
Serial.println(motionState.wheelVelocityAvailable);

Serial.println(F("========================"));
Serial.println(F("===== WHEEL VELOCITIES ====="));

Serial.print(F("Axle Center Forward: "));
Serial.println(
    motionState.axleCenterVelocityForward, 4
);

Serial.print(F("Axle Center Left: "));
Serial.println(
    motionState.axleCenterVelocityLeft, 4
);

Serial.print(F("Left Wheel Linear Velocity: "));
Serial.println(
    motionState.leftWheelGroundVelocity, 4
);

Serial.print(F("Right Wheel Linear Velocity: "));
Serial.println(
    motionState.rightWheelGroundVelocity, 4
);

Serial.print(F("Left Wheel Angular Velocity: "));
Serial.println(
    motionState.leftWheelAngularVelocity, 4
);

Serial.print(F("Right Wheel Angular Velocity: "));
Serial.println(
    motionState.rightWheelAngularVelocity, 4
);

Serial.print(F("Wheel Velocity Available: "));
Serial.println(
    motionState.wheelVelocityAvailable
);

Serial.println(F("============================"));
  }
}
