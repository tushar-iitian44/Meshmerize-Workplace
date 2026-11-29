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

bool stationaryVerificationComplete = false;
bool stationaryVerificationPassed = false;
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
// Update roll and pitch using adaptive complementary filter
updateAttitudeEstimator(imuData.dtSeconds);
// ========================================
// STATIONARY VERIFICATION
// ========================================
// Collect verification samples when requested
updateStationaryVerification();
// ========================================
// GRAVITY COMPENSATION
// ========================================
calculateGravityCompensation();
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
