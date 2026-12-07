
#include <Wire.h>
#include <MPU6050_light.h>
#include <stdint.h>
#include<math.h>
#include <float.h>
#include <string.h>
#include <SPI.h>
// ========================================
// MESHMERIZE — SPI COMMUNICATION
// ========================================
// ========================================
// MAJOR 2.8 — NANO SPI TELEMETRY V1
// ========================================

const uint8_t NANO_CS_PIN = A0;
// ========================================
// MAJOR 4.1 — TB6612FNG PIN DEFINITIONS
// ========================================


bool motorControlArmed = false;
const uint8_t NANO_SPI_REQUEST = 0xA5;
const uint8_t NANO_SPI_HEADER = 0x5A;
const uint8_t NANO_SPI_COMMAND_HEADER = 0xC3;

const uint8_t NANO_SPI_VERSION = 1;

const uint8_t NANO_SPI_PACKET_SIZE = 19;
const uint8_t NANO_SPI_COMMAND_CRC_INDEX = 9;
const uint8_t NANO_SPI_TELEMETRY_CRC_INDEX = 18;

const uint32_t NANO_SPI_CLOCK_HZ = 125000UL;
const uint32_t NANO_PACKET_TIMEOUT_US = 50000UL;
// ========================================
// STAGE 3 — DEDICATED MOTOR SPI PROTOCOL
// ========================================

const uint8_t NANO_SPI_MOTOR_REQUEST = 0xA6;

const uint8_t NANO_SPI_MOTOR_HEADER = 0xD6;

const uint8_t NANO_SPI_MOTOR_VERSION = 1;

const uint8_t NANO_SPI_MOTOR_PACKET_SIZE = 13;
static_assert(
    sizeof(float) == 4,
    "Motor SPI requires 32-bit float"
);

const uint8_t NANO_SPI_MOTOR_CRC_INDEX = 12;
// ========================================
// STAGE 1 — REMOTE MOTOR COMMAND INTERFACE
// ========================================

enum NanoMotorCommandMode : uint8_t {

    NANO_MOTOR_STOP = 0,
    NANO_MOTOR_RUN  = 1
};


// ========================================
// MOTOR MOTION COMMAND STRUCTURE
// ========================================

struct NanoMotorMotionCommand {

    float forwardVelocityMps;

    float yawRateRadps;

    uint8_t mode;

    uint8_t sequence;

    bool pending;
};


// ========================================
// INITIAL MOTOR COMMAND
// ========================================

NanoMotorMotionCommand nanoMotorMotionCommand = {

    0.0f,              // Forward velocity

    0.0f,              // Angular velocity

    NANO_MOTOR_STOP,   // Initial mode

    0,                 // Sequence number

    true               // Initial command pending

};

// Single in-place full-duplex buffer
uint8_t nanoSPIBuffer[NANO_SPI_PACKET_SIZE] = {};

uint8_t nanoCommandSequence = 0;
uint8_t nanoCommandResponse = 0;
uint8_t nanoAckState = 0;
// 0 = no active acknowledgement
// 1 = acknowledgement pending
// 2 = acknowledgement confirmed

uint16_t nanoAckJunctionId = 0;
// ========================================
// MAJOR 3.4 — UNO COMMAND TRANSMISSION
// ========================================

const uint8_t NANO_CMD_EVENT_RECEIVED = 1;
const uint8_t NANO_CMD_EXECUTION_ACCEPTED = 2;
const uint8_t NANO_CMD_EXECUTION_STARTED = 3;
const uint8_t NANO_CMD_EXECUTION_COMPLETED = 4;
const uint8_t NANO_CMD_COMPLETION_ACKNOWLEDGED = 5;

const uint8_t NANO_EXEC_ACCEPTED = 1;
const uint8_t NANO_EXEC_RUNNING = 2;
const uint8_t NANO_EXEC_COMPLETED = 3;

const uint8_t NANO_MOTION_STOPPED = 1;
const uint8_t NANO_MOTION_FORWARD = 2;
const uint8_t NANO_MOTION_TURNING = 4;

uint8_t nanoPendingCommandType = 0;
uint8_t nanoPendingExecutionStatus = 0;
uint8_t nanoPendingMotionStatus = 0;

bool nanoCommandSequenceSynchronized = false;

uint8_t nanoCompletionMotionStatus = NANO_MOTION_STOPPED;
// ========================================
// DECODED NANO TELEMETRY
// ========================================

struct NanoTelemetry {

    uint8_t sequence;
    uint8_t statusFlags;
    uint8_t lineState;

    int16_t linePositionUm;

    uint8_t confidence;
    uint8_t sensorFaultMask;
    uint8_t sensorMask;

    uint16_t junctionId;

    uint8_t source;
    uint8_t pathEvent;
    uint8_t junctionType;

    uint8_t lifecycle;
    uint8_t selectedDirection;

    uint8_t availableExits;
    uint8_t recordFlags;

    uint8_t junctionState;
    uint8_t deadEndState;

    bool commandAckValid;
    uint8_t lastAcceptedCommandSequence;

    bool packetValid;
    bool newSample;
    bool dataFresh;

    uint32_t receiveTimestampUs;
};

NanoTelemetry nanoTelemetry = {};

bool nanoSequenceInitialized = false;

uint8_t nanoLastSequence = 0;

uint16_t nanoDroppedSampleCount = 0;

uint32_t nanoLastFreshPacketUs = 0;
// ========================================
// NANO MEASUREMENT CONSUMPTION
// ========================================

bool nanoLineSequenceInitialized = false;
uint8_t nanoLastConsumedLineSequence = 0;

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

// ========================================
// MAJOR 3.1.1 — EKF STATE DEFINITIONS
// ========================================

// Index of each state in the six-element vector
enum MeshEKFStateIndex : uint8_t {

    EKF_V_FORWARD = 0,  // Forward velocity
    EKF_E_Y,            // Lateral line error
    EKF_E_PSI,          // Heading error relative to line
    EKF_B_AX,           // Forward accelerometer residual bias
    EKF_B_AY,           // Lateral accelerometer residual bias
    EKF_B_GZ,           // Gyroscope Z residual bias

    EKF_STATE_COUNT     // Total number of states = 6
};

// Number of unique elements in symmetric 6x6 covariance
const uint8_t EKF_COVARIANCE_COUNT = 21;


// Main EKF storage structure
struct MeshmerizeEKF {

    // Six estimated state values
    float state[EKF_STATE_COUNT];

    // Packed upper-triangular covariance matrix
    float covariance[EKF_COVARIANCE_COUNT];

    // Indicates whether EKF initialization is complete
    bool initialized;
};


// Global EKF object
MeshmerizeEKF meshmerizeEKF = {};

// =============// ========================================
// MAJOR 3.4 — JUNCTION REFERENCE
// ========================================

struct MeshEKFJunctionReference {

    uint16_t lastJunctionId;
    uint16_t junctionId;

    float entryHeadingErrorRad;
    float entryYawRelativeRad;

    float routeAngleRad;
    float requiredTurnRad;

    // MAJOR 3.4.3 — TURN PROGRESS
    float turnStartYawRelativeRad;
    float turnProgressRad;
    float turnRemainingRad;

    bool captured;
    bool executionStarted;
    bool turnAngleReached;
        // MAJOR 3.4.4 — OUTGOING REFERENCE
    uint8_t stableOutgoingSamples;
    bool outgoingReferenceAnchored;
};

MeshEKFJunctionReference meshEkfJunction = {};

//===========================
// MAJOR 3.2.1 — IMU NOISE STORAGE
// ========================================

struct MeshEKFSensorNoise {

    // Accelerometer variances: (m/s^2)^2
    float forwardAccelVariance;
    float lateralAccelVariance;

    // Gyroscope variances: (rad/s)^2
    float gyroBodyYVariance;
    float gyroBodyZVariance;

    // Indicates successful calibration conversion
    bool valid;
};


// Global calibrated noise storage
MeshEKFSensorNoise meshEkfSensorNoise = {};


// Global objects
MotionState motionState = {};

MotionEstimatorHistory motionHistory = {};

bool sampleAvailable = false;
const uint32_t SAMPLE_PERIOD_US = 10000UL; 
const uint32_t PRINT_PERIOD_US = 1000000UL; 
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
bool stationaryGyroBiasUpdateAttempted = false;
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
// MAJOR 3.2.5 — SPARSE JACOBIAN STORAGE
// ========================================

struct MeshEKFTransitionTerms {

    // F[0][3]
    float dV_dBax;

    // F[1][0]
    float dEy_dV;

    // F[1][2]
    float dEy_dEpsi;

    // F[2][5]
    float dEpsi_dBgz;

    bool valid;
};
// ========================================
// MAJOR 3.3.2.3 — ZUPT MEASUREMENT NOISE
// ========================================

const float EKF_ZUPT_MEASUREMENT_VARIANCE =
    0.0001f;
// ========================================
// MAJOR 3.1.2 — COVARIANCE INDEXING
// ========================================

bool meshEkfCovarianceIndex(
    uint8_t row,
    uint8_t col,
    uint8_t &index
) {

    // Check matrix boundaries
    if (row >= EKF_STATE_COUNT ||
        col >= EKF_STATE_COUNT) {

        return false;
    }

    // Ensure upper-triangular ordering
    if (row > col) {

        uint8_t temp = row;
        row = col;
        col = temp;
    }

    // Calculate the first packed index of this row
    uint8_t rowStart =
        (row * (2U * EKF_STATE_COUNT - row + 1U)) / 2U;

    // Calculate final packed index
    index = rowStart + (col - row);

    return true;
}

// ========================================
// MAJOR 3.1.3 — COVARIANCE GETTER
// ========================================

bool meshEkfGetCovariance(
    uint8_t row,
    uint8_t col,
    float &value
) {

    uint8_t index;

    // Find the packed storage index
    if (!meshEkfCovarianceIndex(row, col, index)) {
        return false;
    }

    // Retrieve covariance value
    value = meshmerizeEKF.covariance[index];

    return true;
}


// ========================================
// MAJOR 3.1.3 — COVARIANCE SETTER
// ========================================

bool meshEkfSetCovariance(
    uint8_t row,
    uint8_t col,
    float value
) {

    uint8_t index;

    // Find the packed storage index
    if (!meshEkfCovarianceIndex(row, col, index)) {
        return false;
    }

    // Store covariance value
    meshmerizeEKF.covariance[index] = value;

    return true;
}

// ========================================
// FLASH-SAVING SHARED HELPERS
// (one copy of each instead of repeated inline code)
// ========================================
bool isFiniteFloat(float value) __attribute__((noinline));

// True when dt is outside the accepted 1-50 ms window
// (NaN is NOT flagged here, exactly like the old inline test)
static bool __attribute__((noinline)) dtInvalid(float dtSeconds) {
    return dtSeconds < 0.001f || dtSeconds > 0.050f;
}

// True only for a real number inside the 1-50 ms window
// (NaN and infinity are rejected)
static bool __attribute__((noinline)) dtInWindow(float dtSeconds) {
    return dtSeconds >= 0.001f && dtSeconds <= 0.050f;
}

// Direct packed-covariance accessor for internal use.
// Indices are always valid inside the EKF code, so no bool/ref plumbing.
static float & __attribute__((noinline)) meshCov(uint8_t row, uint8_t col) {

    if (row > col) {
        uint8_t temp = row;
        row = col;
        col = temp;
    }

    return meshmerizeEKF.covariance[
        (row * (2U * EKF_STATE_COUNT - row + 1U)) / 2U + (col - row)
    ];
}

// ========================================
// MAJOR 3.1.4 — EKF INITIALIZATION
// ========================================

bool meshEkfInitialize(
    const float initialState[EKF_STATE_COUNT],
    const float initialVariance[EKF_STATE_COUNT]
) {

    // Mark EKF as uninitialized until
    // the complete initialization succeeds
    meshmerizeEKF.initialized = false;

    // Validate all initial values
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        // State must be finite
        if (!isFiniteFloat(initialState[i])) {
            return false;
        }

        // Variance must be finite and positive
        float variance = initialVariance[i];

        if (variance <= 0.0f || !isFiniteFloat(variance)) {
            return false;
        }
    }

    // Clear covariance, load states, set diagonal covariance
    for (uint8_t i = 0; i < EKF_COVARIANCE_COUNT; i++) {
        meshmerizeEKF.covariance[i] = 0.0f;
    }

    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {
        meshmerizeEKF.state[i] = initialState[i];
        meshCov(i, i) = initialVariance[i];
    }

    meshmerizeEKF.initialized = true;

    return true;
}

// ========================================
// MAJOR 3.2.1 — LOAD CALIBRATED IMU NOISE
// ========================================

bool meshEkfLoadSensorNoiseFromCalibration(
    const ImuCalibration &cal
) {

    // Invalidate previous noise configuration
    meshEkfSensorNoise.valid = false;

    // Calibration must contain sufficient samples
    if (cal.sampleCount < 2) {
        return false;
    }

    // Standard deviations: accel X, accel Y, gyro Y, gyro Z
    float sigma[4] = {
        cal.accelStdG[0] * STANDARD_GRAVITY_MPS2,
        cal.accelStdG[1] * STANDARD_GRAVITY_MPS2,
        cal.gyroStdDps[1] * DEG_TO_RAD,
        cal.gyroStdDps[2] * DEG_TO_RAD
    };

    // Each must be non-negative and finite
    for (uint8_t i = 0; i < 4; i++) {

        if (sigma[i] < 0.0f || !isFiniteFloat(sigma[i])) {
            return false;
        }
    }

    // Convert standard deviation into variance
    meshEkfSensorNoise.forwardAccelVariance = sigma[0] * sigma[0];
    meshEkfSensorNoise.lateralAccelVariance = sigma[1] * sigma[1];
    meshEkfSensorNoise.gyroBodyYVariance    = sigma[2] * sigma[2];
    meshEkfSensorNoise.gyroBodyZVariance    = sigma[3] * sigma[3];

    // Validate calculated variances
    if (
        !isFiniteFloat(meshEkfSensorNoise.forwardAccelVariance) ||
        !isFiniteFloat(meshEkfSensorNoise.lateralAccelVariance) ||
        !isFiniteFloat(meshEkfSensorNoise.gyroBodyYVariance) ||
        !isFiniteFloat(meshEkfSensorNoise.gyroBodyZVariance)
    ) {
        return false;
    }

    meshEkfSensorNoise.valid = true;

    return true;
}

// ========================================
// MAJOR 3.2.1 — YAW-RATE NOISE VARIANCE
// ========================================

bool meshEkfCalculateYawRateVariance(
    float &variance
) {

    // Calibration noise must be available
    if (!meshEkfSensorNoise.valid) {
        return false;
    }

    float sinRoll = sinf(rollEstimateRad);
    float cosRoll = cosf(rollEstimateRad);
    float cosPitch = cosf(pitchEstimateRad);

    // Avoid Euler-angle singularity
    if (fabsf(cosPitch) < 0.15f) {
        return false;
    }

    // Sensitivity to body Y and Z gyro rates
    float qWeight = sinRoll / cosPitch;
    float rWeight = cosRoll / cosPitch;

    // Propagate independent gyro-axis noise
    variance =
        qWeight * qWeight *
        meshEkfSensorNoise.gyroBodyYVariance

        +

        rWeight * rWeight *
        meshEkfSensorNoise.gyroBodyZVariance;

    if (variance < 0.0f || !isFiniteFloat(variance)) {
        return false;
    }

    return true;
}

// ========================================
// MAJOR 3.2.3 — BIAS RANDOM-WALK NOISE
// ========================================

struct MeshEKFBiasNoise {

    // Bias variance growth per second
    // Units: (m/s^2)^2 / second
    float baxVariancePerSecond;

    // Units: (m/s^2)^2 / second
    float bayVariancePerSecond;

    // Units: (rad/s)^2 / second
    float bgzVariancePerSecond;

    // Configuration validity
    bool valid;
};


// Global bias-noise configuration
MeshEKFBiasNoise meshEkfBiasNoise = {};

// ========================================
// MAJOR 3.2.8 — BIAS PROCESS-NOISE CROSS TERMS
// ========================================

struct MeshEKFProcessNoiseCross {

    // Q[0][3]: velocity / forward bias covariance
    float velocityAccelBias;

    // Q[2][5]: heading / gyro bias covariance
    float headingGyroBias;

    bool valid;
};


MeshEKFProcessNoiseCross meshEkfProcessNoiseCross = {};

// ========================================
// MAJOR 3.2.3 — CONFIGURE BIAS NOISE
// ========================================

bool meshEkfConfigureBiasNoise(
    float baxNoise,
    float bayNoise,
    float bgzNoise
) {

    // Reject previous configuration
    meshEkfBiasNoise.valid = false;

    // All noise intensities must be positive and finite
    if (
        !(baxNoise > 0.0f) ||
        !(bayNoise > 0.0f) ||
        !(bgzNoise > 0.0f) ||

        !(baxNoise < FLT_MAX) ||
        !(bayNoise < FLT_MAX) ||
        !(bgzNoise < FLT_MAX)
    ) {
        return false;
    }

    // Store continuous-time noise intensities
    meshEkfBiasNoise.baxVariancePerSecond = baxNoise;

    meshEkfBiasNoise.bayVariancePerSecond = bayNoise;

    meshEkfBiasNoise.bgzVariancePerSecond = bgzNoise;

    meshEkfBiasNoise.valid = true;

    return true;
}

// ========================================
// MAJOR 3.2.4 — BUILD PROCESS NOISE Q
// ========================================

// ========================================
// MAJOR 3.2.8 — COMPLETE PROCESS-NOISE BUILD
// ========================================

bool meshEkfBuildProcessNoiseDiagonal(
    float dtSeconds,
    float qDiagonal[EKF_STATE_COUNT]
) {

    meshEkfProcessNoiseCross.valid = false;

    if (!meshEkfSensorNoise.valid ||
        !meshEkfBiasNoise.valid ||
        qDiagonal == 0) {

        return false;
    }

    if (dtSeconds <= 0.0f || !isFiniteFloat(dtSeconds)) {
        return false;
    }

    // Calculate yaw-rate measurement variance
    float yawRateVariance = 0.0f;

    if (!meshEkfCalculateYawRateVariance(
            yawRateVariance)) {
        return false;
    }

    float dt2 = dtSeconds * dtSeconds;
    float dt3 = dt2 * dtSeconds;

    float qBax =
        meshEkfBiasNoise.baxVariancePerSecond;

    float qBay =
        meshEkfBiasNoise.bayVariancePerSecond;

    float qBgz =
        meshEkfBiasNoise.bgzVariancePerSecond;


    // Initialize all six diagonal entries
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {
        qDiagonal[i] = 0.0f;
    }


    // 1. Forward velocity
    qDiagonal[EKF_V_FORWARD] =
        meshEkfSensorNoise.forwardAccelVariance * dt2
        +
        qBax * dt3 / 3.0f;


    // 2. Lateral line error
    qDiagonal[EKF_E_Y] = 0.0f;


    // 3. Heading error
    qDiagonal[EKF_E_PSI] =
        yawRateVariance * dt2
        +
        qBgz * dt3 / 3.0f;


    // 4. Forward accelerometer bias
    qDiagonal[EKF_B_AX] =
        qBax * dtSeconds;


    // 5. Lateral accelerometer bias
    qDiagonal[EKF_B_AY] =
        qBay * dtSeconds;


    // 6. Gyroscope Z bias
    qDiagonal[EKF_B_GZ] =
        qBgz * dtSeconds;


    // Calculate bias-related cross covariance
    meshEkfProcessNoiseCross.velocityAccelBias =
        -0.5f * qBax * dt2;

    meshEkfProcessNoiseCross.headingGyroBias =
        -0.5f * qBgz * dt2;


    // Validate all diagonal entries
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        if (qDiagonal[i] < 0.0f ||
            !isFiniteFloat(qDiagonal[i])) {

            return false;
        }
    }


    // Validate cross covariance entries
    if (
        !isFiniteFloat(meshEkfProcessNoiseCross.velocityAccelBias) ||
        !isFiniteFloat(meshEkfProcessNoiseCross.headingGyroBias)
    ) {
        return false;
    }

    meshEkfProcessNoiseCross.valid = true;

    return true;
}

// ========================================
// MAJOR 3.2.5 — BUILD TRANSITION JACOBIAN
// ========================================

bool meshEkfBuildTransitionTerms(
    float dtSeconds,
    MeshEKFTransitionTerms &terms
) {

    terms.valid = false;

    if (!meshmerizeEKF.initialized) {
        return false;
    }

    // Validate sampling interval
    if (dtSeconds <= 0.0f || !isFiniteFloat(dtSeconds)) {
        return false;
    }

    // Read and validate current EKF states
    float velocity =
        meshmerizeEKF.state[EKF_V_FORWARD];

    float headingError =
        meshmerizeEKF.state[EKF_E_PSI];

    if (!isFiniteFloat(velocity) ||
        !isFiniteFloat(headingError)) {

        return false;
    }

    // Trigonometric terms
    float sinHeading = sinf(headingError);
    float cosHeading = cosf(headingError);

    // Four nonzero off-diagonal Jacobian terms
    terms.dV_dBax = -dtSeconds;

    terms.dEy_dV =
        sinHeading * dtSeconds;

    terms.dEy_dEpsi =
        velocity * cosHeading * dtSeconds;

    terms.dEpsi_dBgz = -dtSeconds;

    // Validate calculated terms
    if (
        !isFiniteFloat(terms.dV_dBax) ||
        !isFiniteFloat(terms.dEy_dV) ||
        !isFiniteFloat(terms.dEy_dEpsi) ||
        !isFiniteFloat(terms.dEpsi_dBgz)
    ) {
        return false;
    }

    terms.valid = true;

    return true;
}

// ========================================
// MAJOR 3.2.6 — APPLY COVARIANCE SHEAR
// ========================================

// New value of P[target][k] after the shear
static float __attribute__((noinline)) meshShearValue(
    uint8_t targetRow,
    uint8_t sourceRow,
    uint8_t k,
    float coefficient
) {
    return meshCov(targetRow, k) +
           coefficient * meshCov(sourceRow, k);
}

bool meshEkfApplyCovarianceShear(
    uint8_t targetRow,
    uint8_t sourceRow,
    float coefficient
) {

    // Validate EKF and matrix indices
    if (!meshmerizeEKF.initialized ||
        targetRow >= EKF_STATE_COUNT ||
        sourceRow >= EKF_STATE_COUNT ||
        targetRow == sourceRow) {

        return false;
    }

    // Validate transformation coefficient
    if (!isFiniteFloat(coefficient)) {
        return false;
    }

    float pTargetTarget = meshCov(targetRow, targetRow);
    float pTargetSource = meshCov(targetRow, sourceRow);
    float pSourceSource = meshCov(sourceRow, sourceRow);

    // Calculate transformed diagonal
    float newDiagonal =
        pTargetTarget +
        2.0f * coefficient * pTargetSource +
        coefficient * coefficient * pSourceSource;

    if (!isFiniteFloat(newDiagonal)) {
        return false;
    }

    // FIRST PASS: validate off-diagonal values without writing
    for (uint8_t k = 0; k < EKF_STATE_COUNT; k++) {

        if (k == targetRow) {
            continue;
        }

        if (!isFiniteFloat(
                meshShearValue(
                    targetRow, sourceRow, k, coefficient))) {

            return false;
        }
    }

    // SECOND PASS: update off-diagonal covariance values
    for (uint8_t k = 0; k < EKF_STATE_COUNT; k++) {

        if (k == targetRow) {
            continue;
        }

        float newValue =
            meshShearValue(
                targetRow, sourceRow, k, coefficient);

        meshCov(targetRow, k) = newValue;
    }

    // UPDATE DIAGONAL COVARIANCE
    meshCov(targetRow, targetRow) = newDiagonal;

    return true;
}

// ========================================
// MAJOR 3.2.6 — COVARIANCE PROPAGATION
// ========================================

// Adds a value to one covariance element.
// Fails (without writing) if the result is not finite.
static bool __attribute__((noinline)) meshAddToCovariance(
    uint8_t row,
    uint8_t col,
    float delta
) {
    float updatedValue = meshCov(row, col) + delta;

    if (!isFiniteFloat(updatedValue)) {
        return false;
    }

    meshCov(row, col) = updatedValue;

    return true;
}

bool meshEkfPropagateCovariance(
    const MeshEKFTransitionTerms &terms,
    const float qDiagonal[EKF_STATE_COUNT]
) {

    // STEP 1: Validate inputs
    if (!meshmerizeEKF.initialized ||
        !terms.valid ||
        qDiagonal == 0) {

        return false;
    }

    // Validate all process-noise values
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        if (qDiagonal[i] < 0.0f ||
            !isFiniteFloat(qDiagonal[i])) {

            return false;
        }
    }

    // STEP 2: Apply F P F-transpose using four sparse operations

    // F[1][0] = dEy_dV
    if (!meshEkfApplyCovarianceShear(
            EKF_E_Y,
            EKF_V_FORWARD,
            terms.dEy_dV)) {

        return false;
    }

    // F[1][2] = dEy_dEpsi
    if (!meshEkfApplyCovarianceShear(
            EKF_E_Y,
            EKF_E_PSI,
            terms.dEy_dEpsi)) {

        return false;
    }

    // F[0][3] = dV_dBax
    if (!meshEkfApplyCovarianceShear(
            EKF_V_FORWARD,
            EKF_B_AX,
            terms.dV_dBax)) {

        return false;
    }

    // F[2][5] = dEpsi_dBgz
    if (!meshEkfApplyCovarianceShear(
            EKF_E_PSI,
            EKF_B_GZ,
            terms.dEpsi_dBgz)) {

        return false;
    }

    // STEP 3: Add process-noise Q to covariance diagonal
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        if (!meshAddToCovariance(i, i, qDiagonal[i])) {
            return false;
        }
    }

    // STEP 4: Add bias-related cross terms
    if (!meshEkfProcessNoiseCross.valid) {
        return false;
    }

    // Q[0][3] = Q[3][0]
    if (!meshAddToCovariance(
            EKF_V_FORWARD,
            EKF_B_AX,
            meshEkfProcessNoiseCross.velocityAccelBias)) {

        return false;
    }

    // Q[2][5] = Q[5][2]
    if (!meshAddToCovariance(
            EKF_E_PSI,
            EKF_B_GZ,
            meshEkfProcessNoiseCross.headingGyroBias)) {

        return false;
    }

    return true;
}

// ========================================
// MAJOR 3.2.7 — COMPLETE EKF PREDICTION
// ========================================

bool meshEkfPredict(
    float forwardAccelMps2,
    float measuredYawRateRadps,
    float dtSeconds
) {

    // STEP 1: Validate estimator and inputs
    if (!meshmerizeEKF.initialized) {
        return false;
    }

    if (
        !dtInWindow(dtSeconds) ||
        !isFiniteFloat(forwardAccelMps2) ||
        !isFiniteFloat(measuredYawRateRadps)
    ) {
        return false;
    }

    // STEP 2: Read current state
    float velocity =
        meshmerizeEKF.state[EKF_V_FORWARD];

    float lateralError =
        meshmerizeEKF.state[EKF_E_Y];

    float headingError =
        meshmerizeEKF.state[EKF_E_PSI];

    float biasAx =
        meshmerizeEKF.state[EKF_B_AX];

    float biasGz =
        meshmerizeEKF.state[EKF_B_GZ];

    // STEP 3: Calculate transition Jacobian
    MeshEKFTransitionTerms terms = {};

    if (!meshEkfBuildTransitionTerms(
            dtSeconds,
            terms)) {

        return false;
    }

    // STEP 4: Calculate process noise Q
    float qDiagonal[EKF_STATE_COUNT] = {};

    if (!meshEkfBuildProcessNoiseDiagonal(
            dtSeconds,
            qDiagonal)) {

        return false;
    }

    // STEP 5: Correct measured inputs using residual biases
    float correctedAcceleration =
        forwardAccelMps2 - biasAx;

    float correctedYawRate =
        measuredYawRateRadps - biasGz;

    // STEP 6: Predict forward velocity
    float predictedVelocity =
        velocity +
        correctedAcceleration * dtSeconds;

    // STEP 7: Predict lateral line error
    float predictedLateralError =
        lateralError +
        velocity * sinf(headingError) * dtSeconds;

    // STEP 8: Predict heading error
    float predictedHeadingError =
        wrapAngleRad(
            headingError +
            correctedYawRate * dtSeconds
        );

    // STEP 9: Bias states remain unchanged during prediction

    // STEP 10: Validate predicted states
    if (
        !isFiniteFloat(predictedVelocity) ||
        !isFiniteFloat(predictedLateralError) ||
        !isFiniteFloat(predictedHeadingError)
    ) {
        return false;
    }

    // STEP 11: Propagate covariance
    if (!meshEkfPropagateCovariance(
            terms,
            qDiagonal)) {

        // Covariance may have been partially updated.
        // Prevent further use of an uncertain estimator.
        meshmerizeEKF.initialized = false;

        return false;
    }

    // STEP 12: Commit predicted states
    meshmerizeEKF.state[EKF_V_FORWARD] =
        predictedVelocity;

    meshmerizeEKF.state[EKF_E_Y] =
        predictedLateralError;

    meshmerizeEKF.state[EKF_E_PSI] =
        predictedHeadingError;

    return true;
}

// ========================================
// MAJOR 3.3.1 — SCALAR EKF MEASUREMENT UPDATE
// Reusable for scalar observations
// ========================================

// Joseph-form scalar covariance element
static float __attribute__((noinline)) meshJosephValue(
    uint8_t i,
    uint8_t j,
    const float *covarianceColumn,
    const float *kalmanGain,
    float innovationVariance
) {
    return meshCov(i, j)
        - kalmanGain[i] * covarianceColumn[j]
        - covarianceColumn[i] * kalmanGain[j]
        + kalmanGain[i] *
          innovationVariance *
          kalmanGain[j];
}

// Shared tail of every scalar EKF update:
// gain -> validate state -> validate/commit Joseph covariance -> commit state
static bool __attribute__((noinline)) meshApplyGainUpdate(
    const float *covarianceColumn,
    float innovationVariance,
    float innovation
) {

    float kalmanGain[EKF_STATE_COUNT];

    // Kalman gain
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        kalmanGain[i] =
            covarianceColumn[i] / innovationVariance;

        if (!isFiniteFloat(kalmanGain[i])) {
            return false;
        }
    }

    // Validate updated state values
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        if (!isFiniteFloat(
                meshmerizeEKF.state[i] +
                kalmanGain[i] * innovation)) {

            return false;
        }
    }

    // Validate covariance update (Joseph form)
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        for (uint8_t j = i; j < EKF_STATE_COUNT; j++) {

            float updatedCovariance =
                meshJosephValue(
                    i, j,
                    covarianceColumn,
                    kalmanGain,
                    innovationVariance);

            if (
                !isFiniteFloat(updatedCovariance) ||
                (i == j && updatedCovariance < 0.0f)
            ) {

                return false;
            }
        }
    }

    // Commit covariance updates
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        for (uint8_t j = i; j < EKF_STATE_COUNT; j++) {

            meshCov(i, j) =
                meshJosephValue(
                    i, j,
                    covarianceColumn,
                    kalmanGain,
                    innovationVariance);
        }
    }

    // Commit state corrections
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        meshmerizeEKF.state[i] +=
            kalmanGain[i] * innovation;
    }

    return true;
}

bool meshEkfUpdateScalarStateMeasurement(
    uint8_t observedStateIndex,
    float measurement,
    float measurementVariance
) {

    // STEP 1: Validate estimator and inputs
    if (!meshmerizeEKF.initialized ||
        observedStateIndex >= EKF_STATE_COUNT) {

        return false;
    }

    if (
        !isFiniteFloat(measurement) ||
        measurementVariance <= 0.0f ||
        !isFiniteFloat(measurementVariance)
    ) {

        return false;
    }

    // STEP 2: Working storage
    float covarianceColumn[EKF_STATE_COUNT];

    // STEP 3: Innovation
    float innovation =
        measurement -
        meshmerizeEKF.state[observedStateIndex];

    if (!isFiniteFloat(innovation)) {
        return false;
    }

    // STEP 4: Innovation variance
    float innovationVariance =
        meshCov(observedStateIndex, observedStateIndex) +
        measurementVariance;

    if (innovationVariance <= 0.0f ||
        !isFiniteFloat(innovationVariance)) {

        return false;
    }

    // STEP 5: Covariance column P[:, observed]
    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        covarianceColumn[i] =
            meshCov(i, observedStateIndex);
    }

    // STEPS 6-9: gain, validation, commit
    return meshApplyGainUpdate(
        covarianceColumn,
        innovationVariance,
        innovation);
}
// ========================================
// MAJOR 3.3.1.2 — IR CONFIDENCE TO VARIANCE
// ========================================

bool meshEkfCalculateIRMeasurementVariance(
    uint8_t confidence,
    float &measurementVariance
) {

    const uint8_t MIN_IR_CONFIDENCE = 32;

    // Provisional position uncertainty limits
    const float MAX_POSITION_SIGMA_M = 0.020f;
    const float MIN_POSITION_SIGMA_M = 0.005f;

    // Reject weak observations
    if (confidence < MIN_IR_CONFIDENCE) {
        return false;
    }

    // Normalize confidence to 0–1
    float quality = confidence / 255.0f;

    // Higher confidence means lower uncertainty
    float positionSigma =
        MAX_POSITION_SIGMA_M -
        quality *
        (MAX_POSITION_SIGMA_M - MIN_POSITION_SIGMA_M);

    // Convert standard deviation into variance
    measurementVariance =
        positionSigma * positionSigma;

    return (
        measurementVariance > 0.0f &&
        measurementVariance == measurementVariance &&
        measurementVariance < FLT_MAX
    );
}
// ========================================
// MAJOR 3.3.1.2 — NANO IR MEASUREMENT UPDATE
// ========================================

bool meshEkfApplyIRMeasurement() {

    // ------------------------------------
    // STEP 1: Check EKF initialization
    // ------------------------------------

    if (!meshmerizeEKF.initialized) {
        return false;
    }

    // ------------------------------------
    // STEP 2: Do not use ordinary IR
    // position updates during active junctions
    // ------------------------------------



    // ------------------------------------
    // STEP 3: Retrieve one fresh Nano reading
    // ------------------------------------

    int16_t positionUm = 0;
    uint8_t confidence = 0;

    if (!takeNanoLineMeasurement(
            positionUm,
            confidence)) {

        return false;
    }

    // ------------------------------------
    // STEP 4: Convert micrometres to metres
    // ------------------------------------

    float measurementMetres =
        (float)positionUm * 0.000001f;

    // ------------------------------------
    // STEP 5: Calculate measurement variance
    // ------------------------------------

    float measurementVariance = 0.0f;

    if (!meshEkfCalculateIRMeasurementVariance(
            confidence,
            measurementVariance)) {

        return false;
    }
// ========================================
// MAJOR 3.4 — ADAPTIVE IR RELIABILITY
// ========================================

// Bit 6: Path event latched
// Bit 7: Active junction

if (nanoTelemetry.statusFlags & 0xC0U) {

    // Reduce the influence of IR measurements
    // during junction-related events.
    measurementVariance *= 4.0f;
}

// Validate adjusted measurement variance.

if (
    !isFiniteFloat(measurementVariance) ||
    measurementVariance <= 0.0f
) {
    return false;
}
    // ------------------------------------
    // STEP 6: Calculate innovation
    // ------------------------------------

    float predictedPosition =
        meshmerizeEKF.state[EKF_E_Y];

    float innovation =
        measurementMetres - predictedPosition;

    float innovationVariance =
        meshCov(EKF_E_Y, EKF_E_Y) + measurementVariance;

    if (innovationVariance <= 0.0f ||
        !isFiniteFloat(innovationVariance)) {

        return false;
    }

    // ------------------------------------
    // STEP 7: Reject extreme outliers
    // Four-sigma innovation gate
    // ------------------------------------

    float innovationLimit =
        4.0f * sqrtf(innovationVariance);

    if (fabsf(innovation) > innovationLimit) {
        return false;
    }

    // ------------------------------------
    // STEP 8: Perform EKF scalar correction
    // ------------------------------------

    return meshEkfUpdateScalarStateMeasurement(
        EKF_E_Y,
        measurementMetres,
        measurementVariance
    );
}
// ========================================
// MAJOR 3.4.1 — CAPTURE JUNCTION REFERENCE
// ========================================

// True when the latest Nano packet is valid, fresh, reports an active
// junction record with the given id, and is in the given lifecycle state.
static bool __attribute__((noinline)) nanoJunctionGate(
    uint16_t junctionId,
    uint8_t lifecycle
) {
    return
        nanoTelemetry.packetValid &&
        nanoTelemetry.dataFresh &&
        (nanoTelemetry.statusFlags & 0x80U) &&
        nanoTelemetry.junctionId == junctionId &&
        nanoTelemetry.lifecycle == lifecycle;
}
// ========================================
// JUNCTION TURN ANGLE TUNING
// ========================================

// Additional physical turn compensation
const float JUNCTION_TURN_OVERSHOOT_RAD =
    0.17453293f; // 5 degrees


// Turn completion tolerance
const float JUNCTION_TURN_TOLERANCE_RAD =
    0.05235988f;  // 3 degrees
bool meshEkfCaptureJunctionReference() {

    if (
        !meshmerizeEKF.initialized ||
        !nanoTelemetry.packetValid ||
        !nanoTelemetry.newSample ||
        !nanoTelemetry.dataFresh ||
        !(nanoTelemetry.statusFlags & 0x80U) ||
        nanoTelemetry.junctionId == 0 ||
        nanoTelemetry.lifecycle != 4
    ) {
        return false;
    }

    // Do not capture the same junction twice.
    if (
        nanoTelemetry.junctionId ==
        meshEkfJunction.lastJunctionId
    ) {
        return false;
    }

    float entryHeading =
        meshmerizeEKF.state[EKF_E_PSI];

    float entryYaw =
        motionState.yawRelativeRad;

    if (
        !isFiniteFloat(entryHeading) ||
        !isFiniteFloat(entryYaw)
    ) {
        return false;
    }

    // Determine the selected route angle.
    // ========================================
// DETERMINE NOMINAL ROUTE ANGLE
// ========================================

float routeAngle = 0.0f;

float turnCompensation = 0.0f;

switch (nanoTelemetry.selectedDirection) {

    // LEFT

    case 1:

        routeAngle = 1.57079633f;

        turnCompensation =
            JUNCTION_TURN_OVERSHOOT_RAD;

        break;


    // STRAIGHT

    case 2:

        routeAngle = 0.0f;

        turnCompensation = 0.0f;

        break;


    // RIGHT

    case 4:

        routeAngle = -1.57079633f;

        turnCompensation =
            -JUNCTION_TURN_OVERSHOOT_RAD;

        break;


    default:

        return false;
}

    // Required physical rotation.
// ========================================
// REQUIRED PHYSICAL ROTATION
// WITH DIRECTIONAL COMPENSATION
// ========================================

float requiredRotation =

    wrapAngleRad(
        (routeAngle - entryHeading)
        + turnCompensation
    );

    if (!isFiniteFloat(requiredRotation)) {
        return false;
    }

    // Preserve the incoming segment reference.
    meshEkfJunction.junctionId =
        nanoTelemetry.junctionId;

    meshEkfJunction.lastJunctionId =
        nanoTelemetry.junctionId;

    meshEkfJunction.entryHeadingErrorRad =
        entryHeading;

    meshEkfJunction.entryYawRelativeRad =
        entryYaw;

    meshEkfJunction.routeAngleRad =
        routeAngle;

    meshEkfJunction.requiredTurnRad =
        requiredRotation;
// Initialize turn-progress state for this junction.
meshEkfJunction.turnStartYawRelativeRad = 0.0f;

meshEkfJunction.turnProgressRad = 0.0f;

meshEkfJunction.turnRemainingRad =
    requiredRotation;

meshEkfJunction.executionStarted = false;

meshEkfJunction.turnAngleReached = false;
meshEkfJunction.stableOutgoingSamples = 0;
meshEkfJunction.outgoingReferenceAnchored = false;
    meshEkfJunction.captured = true;

    return true;
}
// ========================================
// MAJOR 3.4.3 — TURN PROGRESS ESTIMATION
// ========================================

bool meshEkfUpdateTurnProgress() {

    if (
        !meshmerizeEKF.initialized ||
        !meshEkfJunction.captured ||
        !meshEkfJunction.executionStarted ||
        !nanoJunctionGate(meshEkfJunction.junctionId, 7)
    ) {
        return false;
    }

    float currentYaw =
        motionState.yawRelativeRad;

    float startYaw =
        meshEkfJunction.turnStartYawRelativeRad;

    float required =
        meshEkfJunction.requiredTurnRad;

    if (
        !isFiniteFloat(currentYaw) ||
        !isFiniteFloat(startYaw) ||
        !isFiniteFloat(required)
    ) {
        return false;
    }

    // Actual rotation since execution started.
    float progress =
        wrapAngleRad(currentYaw - startYaw);

    // Remaining rotation towards the selected route.
    float remaining =
        wrapAngleRad(required - progress);

    if (
        !isFiniteFloat(progress) ||
        !isFiniteFloat(remaining)
    ) {
        return false;
    }

    meshEkfJunction.turnProgressRad =
        progress;

    meshEkfJunction.turnRemainingRad =
        remaining;

    // Avoid accepting rotation in the wrong direction.
    bool correctDirection =
        fabsf(required) <= 0.13962634f ||
        (progress * required > 0.0f);

    // Eight-degree angular tolerance.
// Three-degree angular tolerance.
if (
    correctDirection &&
    fabsf(remaining) <=
        JUNCTION_TURN_TOLERANCE_RAD
) {

    meshEkfJunction.turnAngleReached = true;
}

    return true;
}
// ========================================
// MAJOR 3.4.4 — OUTGOING REFERENCE MANAGEMENT
// ========================================

bool meshEkfUpdateOutgoingReference(uint8_t motionStatus) {

    // ------------------------------------
    // STEP 1: Validate junction execution
    // ------------------------------------

    if (
        !meshmerizeEKF.initialized ||
        !meshEkfJunction.captured ||
        !meshEkfJunction.executionStarted ||
        !meshEkfJunction.turnAngleReached ||
        !nanoJunctionGate(meshEkfJunction.junctionId, 7) ||
        !(nanoTelemetry.recordFlags & 0x02U)
    ) {
        return false;
    }

    if (
        motionStatus != NANO_MOTION_FORWARD &&
        motionStatus != NANO_MOTION_STOPPED
    ) {
        return false;
    }

    // ------------------------------------
    // STEP 2: Reference already anchored
    // Retry completion command if necessary.
    // ------------------------------------

    if (meshEkfJunction.outgoingReferenceAnchored) {
        return nanoReportExecutionCompleted(motionStatus);
    }

    // Count only newly received Nano samples.
    if (!nanoTelemetry.newSample) {
        return false;
    }

    // ------------------------------------
    // STEP 3: Validate outgoing line
    // ------------------------------------

    const uint8_t REQUIRED_FLAGS = 0x1F;
    const uint8_t AMBIGUOUS_FLAG = 0x20;

    bool validOutgoingLine =
        (nanoTelemetry.statusFlags & REQUIRED_FLAGS) ==
            REQUIRED_FLAGS &&
        !(nanoTelemetry.statusFlags & AMBIGUOUS_FLAG) &&
        nanoTelemetry.lineState == 5U &&
        nanoTelemetry.confidence >= 32U;

    if (!validOutgoingLine) {

        meshEkfJunction.stableOutgoingSamples = 0;

        return false;
    }

    // ------------------------------------
    // STEP 4: Confirm three consecutive
    // valid, centered outgoing-line samples.
    // ------------------------------------

    if (
        meshEkfJunction.stableOutgoingSamples < 3
    ) {
        meshEkfJunction.stableOutgoingSamples++;
    }

    if (
        meshEkfJunction.stableOutgoingSamples < 3
    ) {
        return false;
    }

    // ------------------------------------
    // STEP 5: Re-anchor local heading
    // ------------------------------------

    float outgoingHeadingError =
        wrapAngleRad(
            meshmerizeEKF.state[EKF_E_PSI] -
            meshEkfJunction.routeAngleRad
        );

    if (!isFiniteFloat(outgoingHeadingError)) {
        return false;
    }

    // Change only the local heading reference.
    // Do not reset continuous startup-relative yaw.
    meshmerizeEKF.state[EKF_E_PSI] =
        outgoingHeadingError;

    // The reference shift is subtraction of a known
    // route angle, so its Jacobian is identity.
    // Existing covariance remains unchanged.

    meshEkfJunction.outgoingReferenceAnchored = true;

    // ------------------------------------
    // STEP 6: Report physical completion
    // ------------------------------------

    return nanoReportExecutionCompleted(motionStatus);
}
// ========================================
// MAJOR 3.3.2.1 — ZERO VELOCITY UPDATE
// ========================================

bool meshEkfApplyZeroVelocityUpdate(
    bool stationaryVerified,
    float measurementVariance
) {

    // ------------------------------------
    // STEP 1: Check EKF initialization
    // ------------------------------------

    if (!meshmerizeEKF.initialized) {
        return false;
    }

    // ------------------------------------
    // STEP 2: Require verified stationary state
    // ------------------------------------

    if (!stationaryVerified) {
        return false;
    }

    // ------------------------------------
    // STEP 3: Validate measurement variance
    // ------------------------------------

    if (
        measurementVariance <= 0.0f ||
        !isFiniteFloat(measurementVariance)
    ) {
        return false;
    }

    // ------------------------------------
    // STEP 4: Apply zero-velocity observation
    // ------------------------------------

    return meshEkfUpdateScalarStateMeasurement(
        EKF_V_FORWARD,
        0.0f,
        measurementVariance
    );
}
// ========================================
// MAJOR 3.3.2.3 — VERIFIED STATIONARY ZUPT
// ========================================

bool meshEkfApplyVerifiedStationaryZUPT() {

    // STEP 1: EKF must be initialized

    if (!meshmerizeEKF.initialized) {
        return false;
    }

    // STEP 2: Verification must have completed

    if (!stationaryVerificationComplete) {
        return false;
    }

    // STEP 3: Verification must have passed

    if (!stationaryVerificationPassed) {
        return false;
    }

    // STEP 4: Stationary status must remain confirmed

    if (!stationaryConfirmed) {
        return false;
    }

    // STEP 5: Do not update while verification is active

    if (stationaryVerifier.active) {
        return false;
    }

    // STEP 6: Apply zero-velocity observation

    return meshEkfApplyZeroVelocityUpdate(
        true,
        EKF_ZUPT_MEASUREMENT_VARIANCE
    );
}
// ========================================
// MAJOR 3.3.3 — STATIONARY GYRO BIAS UPDATE
// ========================================

bool meshEkfApplyVerifiedStationaryGyroBias() {

    // Require a valid, completed stationary verification.
    if (
        !meshmerizeEKF.initialized ||
        !stationaryVerificationComplete ||
        !stationaryVerificationPassed ||
        !stationaryConfirmed ||
        stationaryVerifier.active ||
        stationaryGyroBiasUpdateAttempted ||
        !meshEkfSensorNoise.valid
    ) {
        return false;
    }

    // The verification batch must contain enough samples.
    uint16_t count = stationaryVerifier.sampleCount;

    if (count < 2) {
        return false;
    }

    // Use the same roll/pitch transformation as yaw estimation.
    float sinRoll = sinf(rollEstimateRad);
    float cosRoll = cosf(rollEstimateRad);
    float cosPitch = cosf(pitchEstimateRad);

    if (
        !isFiniteFloat(sinRoll) ||
        !isFiniteFloat(cosRoll) ||
        !isFiniteFloat(cosPitch) ||
        fabsf(cosPitch) < 0.15f
    ) {
        return false;
    }

    // Average corrected body gyro rates from the verified batch.
    float meanQ = stationaryVerifier.gyroMean[1];
    float meanR = stationaryVerifier.gyroMean[2];

    if (
        !isFiniteFloat(meanQ) ||
        !isFiniteFloat(meanR)
    ) {
        return false;
    }

    // At rest, measured yaw rate is the residual yaw-rate bias.
    float measuredYawRate =
        (meanQ * sinRoll + meanR * cosRoll) / cosPitch;

    if (!isFiniteFloat(measuredYawRate)) {
        return false;
    }

    // Estimate per-sample variance from stationary measurements.
    float denominator = (float)(count - 1);

    float varianceY =
        stationaryVerifier.gyroM2[1] / denominator;

    float varianceZ =
        stationaryVerifier.gyroM2[2] / denominator;

    if (
        !isFiniteFloat(varianceY) ||
        !isFiniteFloat(varianceZ) ||
        varianceY < 0.0f ||
        varianceZ < 0.0f
    ) {
        return false;
    }

    // Do not let observed noise fall below calibrated noise.
    if (varianceY < meshEkfSensorNoise.gyroBodyYVariance) {
        varianceY = meshEkfSensorNoise.gyroBodyYVariance;
    }

    if (varianceZ < meshEkfSensorNoise.gyroBodyZVariance) {
        varianceZ = meshEkfSensorNoise.gyroBodyZVariance;
    }

    // Jacobian of the stationary yaw-rate measurement.
    float weightQ = sinRoll / cosPitch;
    float weightR = cosRoll / cosPitch;

    // Variance of the averaged yaw-rate measurement.
    // Factor 4 conservatively accounts for sample correlation.
    float measurementVariance =
        4.0f *
        (
            weightQ * weightQ * varianceY +
            weightR * weightR * varianceZ
        ) / (float)count;

    // Minimum numerical measurement-noise floor.
    if (measurementVariance < 1.0e-8f) {
        measurementVariance = 1.0e-8f;
    }

    if (!isFiniteFloat(measurementVariance)) {
        return false;
    }

    // Innovation relative to estimated residual gyro bias.
    float innovation =
        measuredYawRate -
        meshmerizeEKF.state[EKF_B_GZ];

    // Innovation variance.
    float innovationVariance =
        meshCov(EKF_B_GZ, EKF_B_GZ) +
        measurementVariance;

    if (
        !isFiniteFloat(innovation) ||
        !isFiniteFloat(innovationVariance) ||
        innovationVariance <= 0.0f
    ) {
        return false;
    }

    // Six-sigma gate; stationary verification already
    // independently checks the measured gyro statistics.
    float innovationLimit =
        6.0f * sqrtf(innovationVariance);

    // This completed batch must not be reused.
    stationaryGyroBiasUpdateAttempted = true;

    if (fabsf(innovation) > innovationLimit) {
        return false;
    }

    // Reuse existing scalar Joseph-form EKF update.
    return meshEkfUpdateScalarStateMeasurement(
        EKF_B_GZ,
        measuredYawRate,
        measurementVariance
    );
}
// ========================================
// MAJOR 3.3.4 — LATERAL ACCELERATION UPDATE
// ========================================

bool meshEkfApplyLateralAccelerationMeasurement() {

    // Retain previous measured yaw rate for angular acceleration.
    static bool rateHistoryValid = false;
    static float previousYawRate = 0.0f;

    // STEP 1: Validate estimator and sensor data.

    if (
        !meshmerizeEKF.initialized ||
        !sampleAvailable ||
        !attitudeInitialized ||
        !meshEkfSensorNoise.valid
    ) {
        rateHistoryValid = false;
        return false;
    }

    float dt = imuData.dtSeconds;
    float omega = motionState.yawRateRadps;

    if (
        !dtInWindow(dt) ||
        !isFiniteFloat(omega)
    ) {
        rateHistoryValid = false;
        return false;
    }

    // STEP 2: Estimate angular acceleration.

    float alpha = 0.0f;

    if (stationaryConfirmed) {

        // Verified stationary: angular acceleration is zero.
        previousYawRate = omega;
        rateHistoryValid = true;
    }
    else {

        if (!rateHistoryValid) {
            previousYawRate = omega;
            rateHistoryValid = true;
            return false;
        }

        alpha = (omega - previousYawRate) / dt;

        previousYawRate = omega;
    }

    if (!isFiniteFloat(alpha)) {
        return false;
    }

    // STEP 3: Reject unreliable acceleration measurements.

    if (
        highDynamicMotionHint ||
        attitudeEstimateDegraded ||
        accelerometerConfidence < 0.35f
    ) {
        return false;
    }

    // STEP 4: Obtain the calibrated yaw-rate variance.

    float omegaVariance = 0.0f;

    if (!meshEkfCalculateYawRateVariance(omegaVariance)) {
        return false;
    }

    // STEP 5: Estimate angular-acceleration uncertainty.

    float alphaVariance = 0.0f;

    if (!stationaryConfirmed) {
        alphaVariance =
            2.0f * omegaVariance / (dt * dt);
    }

    if (
        !isFiniteFloat(alphaVariance) ||
        alphaVariance < 0.0f
    ) {
        return false;
    }

    // STEP 6: Apply the IMU lever-arm correction.

    float rx = imuOffsetForwardM;
    float ry = imuOffsetLeftM;

    float measuredLateralAcceleration =
        linearAccelBodyMps2[1]
        - alpha * rx
        + omega * omega * ry;

    if (!isFiniteFloat(measuredLateralAcceleration)) {
        return false;
    }

    // STEP 7: Calculate the predicted measurement.

    float vf = meshmerizeEKF.state[EKF_V_FORWARD];
    float bay = meshmerizeEKF.state[EKF_B_AY];
    float bgz = meshmerizeEKF.state[EKF_B_GZ];

    float h0 = omega - bgz;
    float h5 = -vf;

    float predictedMeasurement =
        vf * h0 + bay;

    float innovation =
        measuredLateralAcceleration - predictedMeasurement;

    if (
        !isFiniteFloat(innovation) ||
        !isFiniteFloat(h0) ||
        !isFiniteFloat(h5)
    ) {
        return false;
    }

    // STEP 8: Calculate adaptive measurement variance.

    float confidence = accelerometerConfidence;

    float measurementVariance =
        4.0f * meshEkfSensorNoise.lateralAccelVariance
        / (confidence * confidence);

    float omegaSensitivity =
        2.0f * omega * ry - vf;

    measurementVariance +=
        rx * rx * alphaVariance
        +
        omegaSensitivity * omegaSensitivity * omegaVariance;

    if (measurementVariance < 1.0e-8f) {
        measurementVariance = 1.0e-8f;
    }

    if (
        !isFiniteFloat(measurementVariance) ||
        measurementVariance <= 0.0f
    ) {
        return false;
    }

    // STEP 9: Calculate P * H-transpose.
    // H has only three non-zero elements.

    float covarianceProjection[EKF_STATE_COUNT];

    for (uint8_t i = 0; i < EKF_STATE_COUNT; i++) {

        covarianceProjection[i] =
            meshCov(i, EKF_V_FORWARD) * h0
            +
            meshCov(i, EKF_B_AY)
            +
            meshCov(i, EKF_B_GZ) * h5;

        if (!isFiniteFloat(covarianceProjection[i])) {
            return false;
        }
    }

    // STEP 10: Innovation variance S = HPH' + R.

    float innovationVariance =
        h0 * covarianceProjection[EKF_V_FORWARD]
        +
        covarianceProjection[EKF_B_AY]
        +
        h5 * covarianceProjection[EKF_B_GZ]
        +
        measurementVariance;

    if (
        !isFiniteFloat(innovationVariance) ||
        innovationVariance <= 0.0f
    ) {
        return false;
    }

    // STEP 11: Four-sigma innovation gate.

    float innovationLimit =
        4.0f * sqrtf(innovationVariance);

    if (fabsf(innovation) > innovationLimit) {
        return false;
    }

    // STEPS 12-16: gain, validation, commit.

    return meshApplyGainUpdate(
        covarianceProjection,
        innovationVariance,
        innovation);
}
// ========================================
// MAJOR 3.2.13 — NORMALIZED COVARIANCE
// ========================================

bool meshEkfGetCorrelation(
    uint8_t row,
    uint8_t col,
    float &correlation
) {

    float varianceRow = 0.0f;
    float varianceCol = 0.0f;
    float covarianceValue = 0.0f;

    if (
        !meshEkfGetCovariance(row, row, varianceRow) ||
        !meshEkfGetCovariance(col, col, varianceCol) ||
        !meshEkfGetCovariance(row, col, covarianceValue)
    ) {
        return false;
    }

    if (varianceRow <= 0.0f ||
        varianceCol <= 0.0f) {
        return false;
    }

    if (row == col) {
        correlation = 1.0f;
        return true;
    }

    float denominator =
        sqrtf(varianceRow) * sqrtf(varianceCol);

    if (denominator <= 0.0f ||
        denominator != denominator ||
        denominator > FLT_MAX) {
        return false;
    }

    correlation = covarianceValue / denominator;

    if (correlation != correlation ||
        fabsf(correlation) > FLT_MAX) {
        return false;
    }

    return true;
}

// ========================================
// MAJOR 3.2.13 — COVARIANCE PSD CHECK
// LDL TRANSFORMATION
// ========================================

bool meshEkfCheckCovariancePSD(float tolerance) {

    if (!meshmerizeEKF.initialized ||
        tolerance <= 0.0f ||
        tolerance != tolerance ||
        tolerance > FLT_MAX) {

        return false;
    }

    // 21 floats = 84 bytes
    // Stores lower-triangular LDL decomposition.
    float ldl[EKF_COVARIANCE_COUNT] = {};


    // ------------------------------------
    // STEP 1: Check all covariance values
    // ------------------------------------

    for (uint8_t row = 0;
         row < EKF_STATE_COUNT;
         row++) {

        for (uint8_t col = 0;
             col < EKF_STATE_COUNT;
             col++) {

            float value = 0.0f;
            float transposeValue = 0.0f;

            if (
                !meshEkfGetCovariance(
                    row, col, value) ||

                !meshEkfGetCovariance(
                    col, row, transposeValue)
            ) {
                return false;
            }

            // Reject NaN and infinity
            if (value != value ||
                fabsf(value) > FLT_MAX) {
                return false;
            }

            // Check symmetry
            if (value != transposeValue) {
                return false;
            }

            // Every state must have positive variance
            if (row == col && value <= 0.0f) {
                return false;
            }
        }
    }


    // ------------------------------------
    // STEP 2: Perform LDL decomposition
    //         on normalized covariance
    // ------------------------------------

    for (uint8_t j = 0;
         j < EKF_STATE_COUNT;
         j++) {

        float diagonalSum = 0.0f;

        // Calculate previous contributions
        for (uint8_t k = 0; k < j; k++) {

            uint8_t index =
                (j * (j + 1U)) / 2U + k;

            float lValue = ldl[index];

            uint8_t diagonalIndex =
                (k * (k + 1U)) / 2U + k;

            diagonalSum +=
                lValue * lValue * ldl[diagonalIndex];
        }

        float pivot = 1.0f - diagonalSum;

        if (pivot != pivot ||
            fabsf(pivot) > FLT_MAX ||
            pivot < -tolerance) {

            return false;
        }

        uint8_t diagonalIndex =
            (j * (j + 1U)) / 2U + j;


        // --------------------------------
        // STEP 3: Handle near-zero pivot
        // --------------------------------

        if (pivot <= tolerance) {

            ldl[diagonalIndex] = 0.0f;

            for (uint8_t i = j + 1;
                 i < EKF_STATE_COUNT;
                 i++) {

                float correlation = 0.0f;

                if (!meshEkfGetCorrelation(
                        i, j, correlation)) {
                    return false;
                }

                float residual = correlation;

                for (uint8_t k = 0; k < j; k++) {

                    uint8_t indexIK =
                        (i * (i + 1U)) / 2U + k;

                    uint8_t indexJK =
                        (j * (j + 1U)) / 2U + k;

                    uint8_t indexKK =
                        (k * (k + 1U)) / 2U + k;

                    residual -=
                        ldl[indexIK] *
                        ldl[indexKK] *
                        ldl[indexJK];
                }

                if (fabsf(residual) > tolerance) {
                    return false;
                }

                uint8_t indexIJ =
                    (i * (i + 1U)) / 2U + j;

                ldl[indexIJ] = 0.0f;
            }
        }

        // --------------------------------
        // STEP 4: Normal positive pivot
        // --------------------------------

        else {

            ldl[diagonalIndex] = pivot;

            for (uint8_t i = j + 1;
                 i < EKF_STATE_COUNT;
                 i++) {

                float correlation = 0.0f;

                if (!meshEkfGetCorrelation(
                        i, j, correlation)) {
                    return false;
                }

                float residual = correlation;

                for (uint8_t k = 0; k < j; k++) {

                    uint8_t indexIK =
                        (i * (i + 1U)) / 2U + k;

                    uint8_t indexJK =
                        (j * (j + 1U)) / 2U + k;

                    uint8_t indexKK =
                        (k * (k + 1U)) / 2U + k;

                    residual -=
                        ldl[indexIK] *
                        ldl[indexKK] *
                        ldl[indexJK];
                }

                float lValue = residual / pivot;

                if (lValue != lValue ||
                    fabsf(lValue) > FLT_MAX) {
                    return false;
                }

                uint8_t indexIJ =
                    (i * (i + 1U)) / 2U + j;

                ldl[indexIJ] = lValue;
            }
        }
    }

    return true;
}


// ========================================
// MAJOR 3.2.12 — NUMERICAL PREDICTION TEST
// TEMPORARY VERIFICATION FUNCTION
// ========================================
// ========================================
// QUEUE ONE RELIABLE NANO COMMAND
// ========================================

bool queueNanoSPICommand(
    uint8_t commandType,
    uint8_t executionStatus,
    uint8_t motionStatus
) {

    // Never replace a command awaiting acknowledgement.
    if (
        nanoAckState == 1 ||
        nanoAckJunctionId == 0
    ) {
        return false;
    }

    // A new sequence is allocated only once.
    nanoCommandSequence++;

    nanoPendingCommandType = commandType;
    nanoPendingExecutionStatus = executionStatus;
    nanoPendingMotionStatus = motionStatus;

    nanoAckState = 1;

    return true;
}
// ========================================
// COMMAND 3 — REPORT EXECUTION START
// ========================================

bool nanoReportExecutionStarted(uint8_t motionStatus) {

    if (
        nanoAckState != 2 ||
        nanoPendingCommandType != NANO_CMD_EXECUTION_ACCEPTED ||
        !nanoJunctionGate(nanoAckJunctionId, 4) ||
        !(nanoTelemetry.recordFlags & 0x02U) ||
        !meshEkfJunction.captured ||
        meshEkfJunction.junctionId != nanoTelemetry.junctionId
    ) {
        return false;
    }

    uint8_t expectedMotion = 0;

    if (
        nanoTelemetry.selectedDirection == 1 ||
        nanoTelemetry.selectedDirection == 4
    ) {
        expectedMotion = NANO_MOTION_TURNING;
    }
    else if (nanoTelemetry.selectedDirection == 2) {
        expectedMotion = NANO_MOTION_FORWARD;
    }
    else {
        return false;
    }

    if (motionStatus != expectedMotion) {
        return false;
    }
// Capture yaw at the actual movement-start event.
float startYaw = motionState.yawRelativeRad;

if (
    !isFiniteFloat(startYaw) ||
    !meshEkfJunction.captured ||
    meshEkfJunction.junctionId != nanoAckJunctionId
) {
    return false;
}


   if (!queueNanoSPICommand(
        NANO_CMD_EXECUTION_STARTED,
        NANO_EXEC_RUNNING,
        motionStatus
    )) {
    return false;
}

// Actual movement has started.
// Invalidate previous stationary state.
// Store the physical turn reference.
meshEkfJunction.turnStartYawRelativeRad =
    startYaw;

meshEkfJunction.turnProgressRad = 0.0f;

meshEkfJunction.turnRemainingRad =
    meshEkfJunction.requiredTurnRad;

meshEkfJunction.executionStarted = true;

meshEkfJunction.turnAngleReached =
    fabsf(meshEkfJunction.requiredTurnRad) <= 0.13962634f;

notifyRobotMotionStarted();

return true;
}
// ========================================
// COMMAND 4 — REPORT EXECUTION COMPLETION
// ========================================

bool nanoReportExecutionCompleted(uint8_t motionStatus) {

    if (
        nanoAckState != 2 ||
        nanoPendingCommandType != NANO_CMD_EXECUTION_STARTED ||
        !nanoJunctionGate(nanoAckJunctionId, 7) ||
        !(nanoTelemetry.recordFlags & 0x02U) ||
        !meshEkfJunction.captured ||
        meshEkfJunction.junctionId != nanoTelemetry.junctionId
    ) {
        return false;
    }

    if (
        motionStatus != NANO_MOTION_STOPPED &&
        motionStatus != NANO_MOTION_FORWARD
    ) {
        return false;
    }

    if (!queueNanoSPICommand(
            NANO_CMD_EXECUTION_COMPLETED,
            NANO_EXEC_COMPLETED,
            motionStatus
        )) {
        return false;
    }

   nanoCompletionMotionStatus = motionStatus;

// Re-verify stationarity only when the drive system
// confirms that the robot has physically stopped.
if (motionStatus == NANO_MOTION_STOPPED) {

    requestStationaryVerification(true);
}

return true;
}
// Running mean / sum-of-squares update (Welford), single copy
static void __attribute__((noinline)) welfordUpdate(
    float &mean,
    float &m2,
    float value,
    float n
) {
    float delta = value - mean;

    mean += delta / n;

    m2 += delta * (value - mean);
}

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
                welfordUpdate(
                    mean[axis],
                    M2[axis],
                    readings[axis],
                    (float)sampleCount
                );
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

    // Finite <=> exponent field is not all ones
    // (false for NaN and +/- infinity, true for everything else)
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));

    return (bits & 0x7F800000UL) != 0x7F800000UL;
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
// Body-frame acceleration of one axis, in g
static float __attribute__((noinline)) accelBodyG(uint8_t axis) {
    return accelBodyMps2[axis] / STANDARD_GRAVITY_MPS2;
}

float calculateAccelerometerConfidence(float &magnitudeG) {

    float ax = accelBodyG(0);
    float ay = accelBodyG(1);
    float az = accelBodyG(2);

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

    if (dtInvalid(dtSeconds)) {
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

    if (dtInvalid(dtSeconds)) {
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
        accelBodyG(0),
        accelBodyG(1),
        accelBodyG(2)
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
stationaryGyroBiasUpdateAttempted = false;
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
        welfordUpdate(
            stationaryVerifier.gyroMean[i],
            stationaryVerifier.gyroM2[i],
            gyroBodyRadps[i],
            n
        );

        // Accelerometer statistics in g
        welfordUpdate(
            stationaryVerifier.accelMeanG[i],
            stationaryVerifier.accelM2G[i],
            accelBodyG(i),
            n
        );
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

    // Previous stationary verification is no longer valid.
    stationaryConfirmed = false;
    stationaryVerificationComplete = false;
    stationaryVerificationPassed = false;

    // Update public motion status.
    motionState.stationary = false;

    // Cancel an unfinished stationary verification.
    stationaryVerifier.active = false;

    // Do not integrate using the previous stationary sample.
    motionHistory.accelerationHistoryAvailable = false;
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
// MAJOR 3.2.10 — TEMPORARY IMU DATA LOGGER
// ========================================



// ========================================
// STEP 1.4.2 — RELATIVE YAW ESTIMATION
// ========================================

bool updateRelativeYaw(float dtSeconds) {

    // Ensure initial orientation is available
    if (!attitudeInitialized) {
        return false;
    }

    // Validate sampling interval
    if (dtInvalid(dtSeconds)) {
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

    if (dtInvalid(dtSeconds)) {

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

// sqrt of the sum of squares of three scaled noise terms
static float __attribute__((noinline)) noise3D(
    const float values[3],
    float scale
) {
    float x = values[0] * scale;
    float y = values[1] * scale;
    float z = values[2] * scale;

    return sqrtf(x * x + y * y + z * z);
}

void updateMotionReliability(float dtSeconds) {

    if (!motionReliability.initialized) {
        initializeMotionReliability();
        return;
    }

    uint32_t nowUs = micros();


    // ====================================
    // 1. SAMPLING-TIME VALIDATION
    // ====================================

    bool dtValid = dtInWindow(dtSeconds);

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

    float accelNoise3D = noise3D(
        imuCalibration.accelStdG,
        STANDARD_GRAVITY_MPS2
    );

    const float DEG_TO_RAD_F =
        0.01745329252f;

    float gyroNoise3D = noise3D(
        imuCalibration.gyroStdDps,
        DEG_TO_RAD_F
    );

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

    bool timingValid = dtInWindow(dtSeconds);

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
// MESHMERIZE — SPI COMMUNICATION FUNCTION
// ========================================

// ========================================
// RECEIVE AND DECODE NANO IR DATA
// ========================================

// ========================================
// INITIALIZE NANO SPI
// ========================================
uint8_t calculateNanoSPIcrc8(
    const uint8_t *data,
    uint8_t length
) {

    uint8_t crc = 0;

    for (uint8_t i = 0; i < length; i++) {

        crc ^= data[i];

        for (uint8_t bit = 0; bit < 8; bit++) {

            if (crc & 0x80) {
                crc = (crc << 1) ^ 0x07;
            }
            else {
                crc <<= 1;
            }
        }
    }

    return crc;
}
// ========================================
// VALIDATE NANO TELEMETRY FIELD RANGES
// ========================================

bool validateNanoTelemetryFields(
    const uint8_t *frame
) {

    // Line state: 0–9
    if (frame[4] > 9) return false;

    // Sensor fault mask: six sensors
    if (frame[8] & 0xC0U) return false;

    // Sensor mask: six sensors
    if (frame[9] & 0xC0U) return false;

    // Source: NONE, FULL JUNCTION, PATH EVENT
    if ((frame[12] & 0x03U) > 2) return false;

    // Path event: 0–5
    if (((frame[12] >> 2) & 0x07U) > 5) return false;

    // Junction type: 0–4
    if (((frame[12] >> 5) & 0x07U) > 4) return false;

    // Lifecycle: 0–9
    if ((frame[13] & 0x0FU) > 9) return false;

    // Direction: NONE, LEFT, STRAIGHT, RIGHT
    uint8_t direction = (frame[13] >> 4) & 0x07U;

    if (
        direction != 0 &&
        direction != 1 &&
        direction != 2 &&
        direction != 4
    ) {
        return false;
    }

    // Bit 7 is reserved
    if (frame[13] & 0x80U) return false;
    if (frame[14] & 0x80U) return false;

    // Junction state: 0–5
    if ((frame[15] & 0x07U) > 5) return false;

    // Dead-end state: 0–5
    if (((frame[15] >> 3) & 0x07U) > 5) return false;

    // Bits 6–7 reserved
    if (frame[15] & 0xC0U) return false;

    // Byte 16: acknowledgement-valid bit only
    if (frame[16] & 0xFEU) return false;

    return true;
}
// ========================================
// MAJOR 4.4 — NORMAL LINE FOLLOWING
// ========================================

// ========================================
// MAJOR 4.4 + 4.5 — MOTION CONTROLLER
// ========================================

static float __attribute__((noinline)) lineTrackYawRate(
    float forwardSpeed, float ey, float epsi, float yawRate)
{
    (void)forwardSpeed;
    return -(12.0f * ey + 1.5f * epsi) - 0.10f * yawRate;
}
// Computes the requested motion for the current telemetry/EKF state.
// Returns false whenever the drive must be stopped.
static bool computeLineFollowingCommand(
    float &forwardSpeed,
    float &desiredYawRate,
    bool &startExecution,
    uint8_t &executionMotion
) {

    uint8_t flags = nanoTelemetry.statusFlags;

    bool junctionActive = flags & 0x80U;
    bool pathEvent = flags & 0x40U;

    // Required estimator and telemetry state
    if (
        !meshmerizeEKF.initialized ||
        !motionState.valid ||
        !nanoTelemetry.packetValid ||
        !nanoTelemetry.dataFresh ||
        (flags & 0x03U) != 0x03U
    ) {
        return false;
    }

    // Dead-end state is handled elsewhere: stop here
    if (nanoTelemetry.deadEndState != 0) {
        return false;
    }

    // Estimator values
    float ey = meshmerizeEKF.state[EKF_E_Y];
    float epsi = meshmerizeEKF.state[EKF_E_PSI];

    float yawRate =
        motionState.yawRateRadps -
        meshmerizeEKF.state[EKF_B_GZ];

    if (
        !isFiniteFloat(ey) ||
        !isFiniteFloat(epsi) ||
        !isFiniteFloat(yawRate)
    ) {
        return false;
    }

    // Valid current line measurement
    bool lineValid =
        (flags & 0x1FU) == 0x1FU &&
        !(flags & 0x20U) &&
        nanoTelemetry.lineState >= 5 &&
        nanoTelemetry.lineState <= 7 &&
        nanoTelemetry.confidence >= 32;

    forwardSpeed = 0.10f;
    desiredYawRate = 0.0f;
    startExecution = false;
    executionMotion = 0;

    uint8_t lifecycle = nanoTelemetry.lifecycle;

    if (
        junctionActive ?
            (lifecycle >= 1 && lifecycle <= 3) :
            pathEvent
    ) {

        // Approaching junction / path event: follow line if valid,
        // otherwise slow down and hold heading
        if (lineValid) {

            desiredYawRate =
                lineTrackYawRate(
                    forwardSpeed, ey, epsi, yawRate);
        }
        else {

            forwardSpeed = 0.08f;

            desiredYawRate =
                -0.30f * epsi - 0.12f * yawRate;
        }
    }
    else if (junctionActive) {

        if (
            lifecycle == 4 ||
            lifecycle == 7 ||
            lifecycle == 8
        ) {

            // Captured junction record must match telemetry
            if (
                !meshEkfJunction.captured ||
                meshEkfJunction.junctionId !=
                    nanoTelemetry.junctionId
            ) {
                return false;
            }

            uint8_t direction =
                nanoTelemetry.selectedDirection;

            if (
                direction == 1 ||
                direction == 4
            ) {
                executionMotion = NANO_MOTION_TURNING;
            }
            else if (direction == 2) {
                executionMotion = NANO_MOTION_FORWARD;
            }
            else {
                return false;
            }

            if (lifecycle == 4) {

                if (!meshEkfJunction.executionStarted) {

                    if (
                        nanoAckState != 2 ||
                        nanoPendingCommandType !=
                            NANO_CMD_EXECUTION_ACCEPTED ||
                        !(nanoTelemetry.recordFlags & 0x02U)
                    ) {
                        return false;
                    }

                    startExecution = true;
                }
                else if (
                    nanoPendingCommandType !=
                    NANO_CMD_EXECUTION_STARTED
                ) {
                    return false;
                }
            }
            else if (lifecycle == 7) {

                if (
                    !meshEkfJunction.executionStarted ||
                    (
                        nanoPendingCommandType !=
                            NANO_CMD_EXECUTION_STARTED &&
                        !meshEkfJunction.outgoingReferenceAnchored
                    )
                ) {
                    return false;
                }
            }
            else if (
                lifecycle == 8 &&
                !meshEkfJunction.outgoingReferenceAnchored
            ) {
                return false;
            }

            if (!meshEkfJunction.turnAngleReached) {

                // Rotate toward the selected exit
                forwardSpeed = 0.07f;

                desiredYawRate =
                    2.0f * meshEkfJunction.turnRemainingRad
                    - 0.25f * yawRate;
            }
            else if (
                direction == 2 ||
                meshEkfJunction.outgoingReferenceAnchored
            ) {

                // Follow the line again
                if (lineValid) {

                    forwardSpeed = 0.10f;

                    desiredYawRate =
                        lineTrackYawRate(
                            forwardSpeed, ey, epsi, yawRate);
                }
                else {

                    forwardSpeed = 0.06f;

                    desiredYawRate = -0.12f * yawRate;
                }
            }
            else {

                // Turn complete, outgoing line not yet anchored
                forwardSpeed = 0.06f;

                desiredYawRate =
                    (lineValid ? -0.8f * ey : 0.0f)
                    - 0.20f * yawRate;
            }
        }
        else {
            return false;
        }
    }
    else {

        // Normal line following requires a valid line
        if (!lineValid) {
            return false;
        }

        desiredYawRate =
            lineTrackYawRate(
                forwardSpeed, ey, epsi, yawRate);
    }

    return true;
}
// ========================================
// STAGE 1 — PUBLISH MOTOR STOP
// ========================================

static void publishNanoMotorStopCommand() {

    nanoMotorMotionCommand.forwardVelocityMps = 0.0f;

    nanoMotorMotionCommand.yawRateRadps = 0.0f;

    nanoMotorMotionCommand.mode = NANO_MOTOR_STOP;

    nanoMotorMotionCommand.sequence++;

    nanoMotorMotionCommand.pending = true;
}
// ========================================
// STAGE 1 — PUBLISH MOTOR RUN
// ========================================

static bool publishNanoMotorRunCommand(
    float forwardVelocityMps,
    float yawRateRadps
) {

    // Validate motion commands and wheel geometry.

    if (
        !isFiniteFloat(forwardVelocityMps) ||
        !isFiniteFloat(yawRateRadps) ||
        !isFiniteFloat(wheelTrackWidthM) ||
        !isFiniteFloat(wheelRadiusM) ||
        wheelTrackWidthM <= 0.0f ||
        wheelRadiusM <= 0.0f
    ) {

        publishNanoMotorStopCommand();

        return false;
    }


    // Store desired robot motion.

    nanoMotorMotionCommand.forwardVelocityMps =
        forwardVelocityMps;

    nanoMotorMotionCommand.yawRateRadps =
        yawRateRadps;


    // Set RUN mode.

    nanoMotorMotionCommand.mode = NANO_MOTOR_RUN;

    nanoMotorMotionCommand.sequence++;

    nanoMotorMotionCommand.pending = true;

    return true;
}
// ========================================
// STAGE 4 — MOTOR ARMING READINESS
// ========================================

static bool motorArmConditionsMet() {

    const uint8_t flags = nanoTelemetry.statusFlags;


    // EKF must be initialized and valid.

    if (
        !meshmerizeEKF.initialized ||
        !motionState.valid
    ) {
        return false;
    }


    // Nano telemetry must be valid and fresh.

    if (
        !nanoTelemetry.packetValid ||
        !nanoTelemetry.dataFresh
    ) {
        return false;
    }


    // All required IR status flags must be present.

    if ((flags & 0x1FU) != 0x1FU) {

        return false;
    }


    // Reject ambiguous patterns, path events
    // and active junctions during initial arming.

    if (flags & 0xE0U) {

        return false;
    }


    // Sensor health.

    if (nanoTelemetry.sensorFaultMask != 0) {

        return false;
    }


    // Require a reliable line measurement.

    if (
        nanoTelemetry.lineState < 5 ||
        nanoTelemetry.lineState > 7 ||
        nanoTelemetry.confidence < 32
    ) {
        return false;
    }


    // Do not arm during dead-end handling.

    if (nanoTelemetry.deadEndState != 0) {

        return false;
    }


    // Robot must initially be stationary.

    if (!stationaryConfirmed) {

        return false;
    }


    return true;
}
// ========================================
// STAGE 4 — MOTOR ARM / DISARM INTERFACE
// ========================================
// ========================================
// AUTOMATIC MOTOR ARMING
// BATTERY-POWERED OPERATION
// ========================================

static void updateAutomaticMotorArming() {

    // Remain armed after successful startup.

    if (motorControlArmed) {
        return;
    }

    // Wait until all existing readiness
    // conditions are satisfied.

    if (!motorArmConditionsMet()) {
        return;
    }

    // All checks passed: arm automatically.

    motorControlArmed = true;
}
// ========================================
// STAGE 3 — SEND MOTOR COMMAND TO NANO
// ========================================

static void sendNanoMotorCommandSPI() {

    uint8_t packet[NANO_SPI_MOTOR_PACKET_SIZE] = {};


    // ====================================
    // 1. PREPARE COMMAND HEADER
    // ====================================

    packet[0] = NANO_SPI_MOTOR_HEADER;

    packet[1] = NANO_SPI_MOTOR_VERSION;

    packet[2] = nanoMotorMotionCommand.sequence;


    uint8_t mode = nanoMotorMotionCommand.mode;


    float forwardVelocity =
        nanoMotorMotionCommand.forwardVelocityMps;

    float yawRate =
        nanoMotorMotionCommand.yawRateRadps;


    // ====================================
    // 2. VALIDATE COMMAND MODE
    // ====================================

    if (mode != NANO_MOTOR_RUN) {

        mode = NANO_MOTOR_STOP;

        forwardVelocity = 0.0f;

        yawRate = 0.0f;
    }


    packet[3] = mode;


    // ====================================
    // 3. SERIALIZE FLOAT VALUES
    // ====================================

    // Both boards use ATmega328P and 32-bit float.

    memcpy(
        &packet[4],
        &forwardVelocity,
        sizeof(float)
    );


    memcpy(
        &packet[8],
        &yawRate,
        sizeof(float)
    );


    // ====================================
    // 4. CALCULATE MOTOR PACKET CRC
    // ====================================

    packet[NANO_SPI_MOTOR_CRC_INDEX] =

        calculateNanoSPIcrc8(
            packet,
            NANO_SPI_MOTOR_CRC_INDEX
        );


    // ====================================
    // 5. START SPI TRANSACTION
    // ====================================

    SPI.beginTransaction(
        SPISettings(
            NANO_SPI_CLOCK_HZ,
            MSBFIRST,
            SPI_MODE0
        )
    );


    digitalWrite(NANO_CS_PIN, LOW);

    delayMicroseconds(2);


    // Request the dedicated motor receiver.

    SPI.transfer(NANO_SPI_MOTOR_REQUEST);

    delayMicroseconds(10);


    // ====================================
    // 6. TRANSMIT 13-BYTE MOTOR FRAME
    // ====================================

    for (
        uint8_t i = 0;
        i < NANO_SPI_MOTOR_PACKET_SIZE;
        i++
    ) {

        SPI.transfer(packet[i]);

        if (i + 1 < NANO_SPI_MOTOR_PACKET_SIZE) {

            delayMicroseconds(10);
        }
    }


    // ====================================
    // 7. END SPI TRANSACTION
    // ====================================

    delayMicroseconds(2);

    digitalWrite(NANO_CS_PIN, HIGH);

    SPI.endTransaction();


    // The command has been transmitted.
    // Transmission does not itself confirm acceptance.

    nanoMotorMotionCommand.pending = false;
}
// ========================================
// MAJOR 4.4 + 4.5 — MOTION CONTROLLER
// STAGE 1 — REMOTE COMMAND OUTPUT
// ========================================

bool updateNormalLineFollowingController() {

    static bool driveActive = false;


    // ====================================
    // 1. MOTOR CONTROL ARMING
    // ====================================

    if (!motorControlArmed) {

        if (driveActive) {
            publishNanoMotorStopCommand();
        }

        driveActive = false;

        return false;
    }


    // ====================================
    // 2. COMPUTE DESIRED MOTION
    // ====================================

    float forwardSpeed = 0.10f;

    float desiredYawRate = 0.0f;

    bool startExecution = false;

    uint8_t executionMotion = 0;


    if (!computeLineFollowingCommand(
            forwardSpeed,
            desiredYawRate,
            startExecution,
            executionMotion
        )) {

        publishNanoMotorStopCommand();

        driveActive = false;

        return false;
    }


    // ====================================
    // 3. EXISTING YAW-RATE LIMIT
    // ====================================

    if (desiredYawRate > 1.0f)
        desiredYawRate = 1.0f;

    else if (desiredYawRate < -1.0f)
        desiredYawRate = -1.0f;


    // ====================================
    // 4. MOTION-START BOOKKEEPING
    // ====================================

    if (!driveActive) {

        if (
            !startExecution &&
            (!meshEkfJunction.executionStarted ||
             stationaryConfirmed)
        ) {

            notifyRobotMotionStarted();
        }

        driveActive = true;
    }


    // ====================================
    // 5. JUNCTION EXECUTION HANDSHAKE
    // ====================================

    if (
        startExecution &&
        !nanoReportExecutionStarted(executionMotion)
    ) {

        publishNanoMotorStopCommand();

        driveActive = false;

        return false;
    }


    // ====================================
    // 6. PUBLISH MOTION COMMAND TO NANO
    // ====================================

    if (!publishNanoMotorRunCommand(
            forwardSpeed,
            desiredYawRate
        )) {

        driveActive = false;

        return false;
    }


    return true;
}
// ========================================
// STAGE 1 — UNO SPI INITIALIZATION
// ========================================
// ========================================
// STAGE 3 — UNO SPI MASTER INITIALIZATION
// ========================================

void initializeNanoSPI() {

    // ====================================
    // HARDWARE SPI MASTER SS
    // ====================================

    pinMode(10, OUTPUT);

    digitalWrite(10, HIGH);


    // ====================================
    // NANO CHIP SELECT
    // ====================================

    pinMode(NANO_CS_PIN, OUTPUT);

    digitalWrite(NANO_CS_PIN, HIGH);


    // ====================================
    // INITIALIZE SPI
    // ====================================

    SPI.begin();
}
// ========================================
// POLL NANO — FULL-DUPLEX TELEMETRY V1
// ========================================
void pollNanoSPI() {

    // ====================================
    // PROCESS LATEST NANO TELEMETRY
    // ====================================

    if (
        nanoTelemetry.packetValid &&
        nanoTelemetry.dataFresh &&
        nanoTelemetry.newSample
    ) {

        // Synchronize command sequence with Nano.
        if (
            !nanoCommandSequenceSynchronized &&
            nanoTelemetry.commandAckValid
        ) {

            nanoCommandSequence =
                nanoTelemetry.lastAcceptedCommandSequence;

            nanoCommandSequenceSynchronized = true;
        }

        bool activeJunction =
            (nanoTelemetry.statusFlags & 0x80U) &&
            nanoTelemetry.junctionId != 0;

        // ====================================
        // PROCESS COMMAND ACKNOWLEDGEMENT
        // ====================================

        if (
            nanoAckState == 1 &&
            nanoTelemetry.commandAckValid &&
            nanoTelemetry.lastAcceptedCommandSequence ==
                nanoCommandSequence
        ) {

            bool matchingJunction =
                nanoTelemetry.junctionId ==
                    nanoAckJunctionId;

            // Command 5 releases the record, so
            // its acknowledgement has junction ID zero.
            if (
                nanoPendingCommandType ==
                    NANO_CMD_COMPLETION_ACKNOWLEDGED &&
                !activeJunction
            ) {
                matchingJunction = true;
            }

            if (matchingJunction) {

                nanoAckState = 2;

                nanoPendingExecutionStatus = 0;
                nanoPendingMotionStatus = 0;
            }
        }

        // ====================================
        // CHECK JUNCTION LIFECYCLE
        // ====================================

        if (!activeJunction) {

            // Do not discard an outstanding command.
            if (nanoAckState != 1) {

                nanoAckState = 0;
                nanoAckJunctionId = 0;

                nanoPendingCommandType = 0;
                nanoPendingExecutionStatus = 0;
                nanoPendingMotionStatus = 0;
            }
        }

        else if (nanoAckState != 1) {

            // --------------------------------
            // NEW JUNCTION: COMMAND 1
            // --------------------------------

            if (
                nanoTelemetry.junctionId !=
                nanoAckJunctionId
            ) {

                nanoAckJunctionId =
                    nanoTelemetry.junctionId;

                nanoAckState = 0;
                nanoPendingCommandType = 0;

                queueNanoSPICommand(
                    NANO_CMD_EVENT_RECEIVED,
                    0,
                    0
                );
            }

            // --------------------------------
            // COMPLETED JUNCTION: COMMAND 5
            // --------------------------------

            else if (
                nanoTelemetry.lifecycle == 8 &&
                (nanoTelemetry.recordFlags & 0x04U)
            ) {

                queueNanoSPICommand(
                    NANO_CMD_COMPLETION_ACKNOWLEDGED,
                    NANO_EXEC_COMPLETED,
                    nanoCompletionMotionStatus
                );
            }

            // --------------------------------
            // RESTORE ACCEPTED COMMAND STATE
            // --------------------------------

            else if (
                nanoTelemetry.lifecycle == 4 &&
                (nanoTelemetry.recordFlags & 0x02U)
            ) {

                nanoAckState = 2;
                nanoPendingCommandType =
                    NANO_CMD_EXECUTION_ACCEPTED;
            }

            // --------------------------------
            // DECISION READY: COMMAND 2
            // --------------------------------

            else if (
                nanoTelemetry.lifecycle == 4 &&
                nanoAckState == 2 &&
                nanoPendingCommandType ==
                    NANO_CMD_EVENT_RECEIVED &&
                meshEkfJunction.captured &&
                meshEkfJunction.junctionId ==
                    nanoTelemetry.junctionId
            ) {

                queueNanoSPICommand(
                    NANO_CMD_EXECUTION_ACCEPTED,
                    NANO_EXEC_ACCEPTED,
                    NANO_MOTION_STOPPED
                );
            }
        }
    }

    // ====================================
    // PREPARE 19-BYTE FULL-DUPLEX BUFFER
    // ====================================

    uint8_t *buffer = nanoSPIBuffer;

    for (
        uint8_t i = 0;
        i < NANO_SPI_PACKET_SIZE;
        i++
    ) {
        buffer[i] = 0;
    }

    buffer[0] = NANO_SPI_COMMAND_HEADER;
    buffer[1] = NANO_SPI_VERSION;
    buffer[2] = nanoCommandSequence;

    // Send the pending command repeatedly
    // until the Nano acknowledges its sequence.
    if (nanoAckState == 1) {

        buffer[3] = nanoPendingCommandType;

        buffer[4] =
            (uint8_t)(nanoAckJunctionId & 0xFFU);

        buffer[5] =
            (uint8_t)(nanoAckJunctionId >> 8);

        buffer[6] = nanoPendingExecutionStatus;
        buffer[7] = nanoPendingMotionStatus;

        buffer[8] = 0;
    }

    // BYTE 9: CRC
    buffer[NANO_SPI_COMMAND_CRC_INDEX] =
        calculateNanoSPIcrc8(
            buffer,
            NANO_SPI_COMMAND_CRC_INDEX
        );

    // ====================================
    // FULL-DUPLEX SPI TRANSACTION
    // ====================================

    SPI.beginTransaction(
        SPISettings(
            NANO_SPI_CLOCK_HZ,
            MSBFIRST,
            SPI_MODE0
        )
    );

    digitalWrite(NANO_CS_PIN, LOW);

    delayMicroseconds(2);

    // Initial request byte
    // Initial request byte
nanoCommandResponse =
    SPI.transfer(NANO_SPI_REQUEST);

// Allow Nano SPI ISR to prepare telemetry byte 0
delayMicroseconds(10);

// Exchange 19 bytes
for (uint8_t i = 0; i < NANO_SPI_PACKET_SIZE; i++) {

    buffer[i] = SPI.transfer(buffer[i]);

    // Allow Nano SPI ISR to prepare the next byte
    if (i + 1 < NANO_SPI_PACKET_SIZE) {
        delayMicroseconds(10);
    }
}
    delayMicroseconds(10);
    digitalWrite(NANO_CS_PIN, HIGH);

    SPI.endTransaction();


    // ====================================
    // VALIDATE TELEMETRY
    // ====================================

    uint32_t nowUs = micros();

   bool valid =
    buffer[0] == NANO_SPI_HEADER &&
buffer[1] == NANO_SPI_VERSION &&
    calculateNanoSPIcrc8(
        buffer,
        NANO_SPI_TELEMETRY_CRC_INDEX
    ) == buffer[NANO_SPI_TELEMETRY_CRC_INDEX] &&
    validateNanoTelemetryFields(buffer);

    nanoTelemetry.packetValid = valid;
    nanoTelemetry.newSample = false;

    if (valid) {

        uint8_t sequence = buffer[2];

        bool acceptNewSample = false;

        if (!nanoSequenceInitialized) {

            acceptNewSample = true;
            nanoSequenceInitialized = true;
        }

        else {

            uint8_t difference =
                sequence - nanoLastSequence;

            if (difference > 0 && difference < 128) {

                acceptNewSample = true;

                if (difference > 1) {
                    nanoDroppedSampleCount +=
                        (uint16_t)(difference - 1);
                }
            }
        }

        if (acceptNewSample) {

            nanoLastSequence = sequence;

            nanoTelemetry.sequence = sequence;
            nanoTelemetry.statusFlags = buffer[3];
            nanoTelemetry.lineState = buffer[4];

            uint16_t positionBits =
                (uint16_t)buffer[5] |
                ((uint16_t)buffer[6] << 8);

            nanoTelemetry.linePositionUm =
                (int16_t)positionBits;

            nanoTelemetry.confidence = buffer[7];
            nanoTelemetry.sensorFaultMask = buffer[8];
            nanoTelemetry.sensorMask = buffer[9];

            nanoTelemetry.junctionId =
                (uint16_t)buffer[10] |
                ((uint16_t)buffer[11] << 8);

            nanoTelemetry.source = buffer[12] & 0x03U;
            nanoTelemetry.pathEvent =
                (buffer[12] >> 2) & 0x07U;

            nanoTelemetry.junctionType =
                (buffer[12] >> 5) & 0x07U;

            nanoTelemetry.lifecycle = buffer[13] & 0x0FU;

            nanoTelemetry.selectedDirection =
                (buffer[13] >> 4) & 0x07U;

            nanoTelemetry.availableExits =
                buffer[14] & 0x07U;

            nanoTelemetry.recordFlags =
                (buffer[14] >> 3) & 0x7FU;

            nanoTelemetry.junctionState =
                buffer[15] & 0x07U;

            nanoTelemetry.deadEndState =
                (buffer[15] >> 3) & 0x07U;

            nanoTelemetry.commandAckValid =
                (buffer[16] & 0x01U) != 0;

            nanoTelemetry.lastAcceptedCommandSequence =
                buffer[17];

            nanoTelemetry.receiveTimestampUs = nowUs;

            nanoTelemetry.newSample = true;

            nanoLastFreshPacketUs = nowUs;
        }
    }

    nanoTelemetry.dataFresh =
        nanoSequenceInitialized &&
        (uint32_t)(nowUs - nanoLastFreshPacketUs)
            <= NANO_PACKET_TIMEOUT_US;
}
// ========================================
// CONSUME ONE FRESH LINE MEASUREMENT
// ========================================

bool takeNanoLineMeasurement(
    int16_t &positionUm,
    uint8_t &confidence
) {

    if (
        !nanoTelemetry.packetValid ||
        !nanoTelemetry.newSample ||
        !nanoTelemetry.dataFresh
    ) {
        return false;
    }

    uint8_t sequence = nanoTelemetry.sequence;

    // Prevent duplicate consumption
    if (
        nanoLineSequenceInitialized &&
        sequence == nanoLastConsumedLineSequence
    ) {
        return false;
    }

    // Mark this sample consumed, even if its
    // measurement is subsequently rejected.

    nanoLastConsumedLineSequence = sequence;
    nanoLineSequenceInitialized = true;

    uint8_t flags = nanoTelemetry.statusFlags;

    const uint8_t REQUIRED_FLAGS = 0x1F;
    const uint8_t AMBIGUOUS_FLAG = 0x20;

    if ((flags & REQUIRED_FLAGS) != REQUIRED_FLAGS) {
        return false;
    }

    if (flags & AMBIGUOUS_FLAG) {
        return false;
    }

    // Accept only valid tracking states:
    // CENTERED=5, LINE_LEFT=6, LINE_RIGHT=7

    if (
        nanoTelemetry.lineState < 5 ||
        nanoTelemetry.lineState > 7
    ) {
        return false;
    }

    positionUm = nanoTelemetry.linePositionUm;
    confidence = nanoTelemetry.confidence;

    return true;
}
void setup() {
  uint32_t setupStartUs = micros();
  Serial.begin(115200);
    // ========================================
  // INITIALIZE SPI COMMUNICATION WITH NANO
  // ========================================
// Keep motor driver disabled during communication testing
initializeNanoSPI();
  Wire.begin();
  byte status = mpu.begin(1, 0);

  if (status != 0) {
    Serial.print(F("MPU initialization failed. Status: "));
    Serial.println(status);
    while (true) {
    }
  }
  // Initialize EKF sensor-noise baselines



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
// ========================================
// INITIALIZE EKF SENSOR-NOISE BASELINES
// ========================================

if (!meshEkfLoadSensorNoiseFromCalibration(imuCalibration)) {

 

    while (true) {
    }
}


Serial.println(F("EKF IMU noise initialized successfully"));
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


    while (true) {
    }
}


// ========================================
// STEP 5: INITIALIZE ESTIMATOR STATE
// ========================================

stationaryConfirmed = false;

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
// MAJOR 3.2.2 — INITIALIZE X0 AND P0
// ========================================

// Initial state estimates:
// [v_forward, e_y, e_psi, b_ax, b_ay, b_gz]

const float initialState[EKF_STATE_COUNT] = {

    0.0f,       // Forward velocity (m/s)
    0.0f,       // Lateral line error (m)
    0.0f,       // Heading error relative to line (rad)
    0.0f,       // Forward accelerometer residual bias (m/s^2)
    0.0f,       // Lateral accelerometer residual bias (m/s^2)
    0.0f        // Gyroscope Z residual bias (rad/s)
};


// Initial covariance diagonal:
// Each value is variance = standard deviation squared

const float initialVariance[EKF_STATE_COUNT] = {

    0.0025f,        // P00: Forward velocity
    0.000625f,      // P11: Lateral error
    0.06853892f,    // P22: Heading error (15 degrees)^2
    0.04f,          // P33: Forward accelerometer bias
    0.04f,          // P44: Lateral accelerometer bias
    0.00007615f     // P55: Gyroscope Z bias
};


// Initialize EKF storage and covariance

if (!meshEkfInitialize(initialState, initialVariance)) {

    while (true) {
        // EKF initialization failed
    }
}

// ========================================
// MAJOR 3.2.11 — CONFIGURE BIAS NOISE
// PROVISIONAL INITIAL PARAMETERS
// ========================================

if (!meshEkfConfigureBiasNoise(
        1.0e-10f,     // Forward accelerometer bias
        3.0e-10f,     // Lateral accelerometer bias
        2.0e-10f      // Gyroscope Z bias
    )) {

    // Prevent estimator operation
    // if bias-noise configuration fails

    while (true) {
    }
}

if (!requestStationaryVerification(true)) {

  

    while (true) {
    }
}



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

// ========================================
// STATIONARY VERIFICATION STATUS
// ========================================


// 3. Estimate relative yaw
bool yawValid =
    updateRelativeYaw(imuData.dtSeconds);


// 4. Gravity compensation
calculateGravityCompensation();
// ========================================
// MAJOR 3.2.14 — LIVE EKF PREDICTION
// SHADOW VALIDATION MODE
// ========================================

if (
    sampleAvailable &&
    yawValid &&
    meshmerizeEKF.initialized &&
    meshEkfSensorNoise.valid &&
    meshEkfBiasNoise.valid &&
    dtInWindow(imuData.dtSeconds)
) {

    if (!meshEkfPredict(
            linearAccelBodyMps2[0],
            motionState.yawRateRadps,
            imuData.dtSeconds
        )) {

        meshmerizeEKF.initialized = false;
    }
}
//======================================
// MAJOR 3.2.14 — LIVE EKF PREDICTION
// SHADOW VALIDATION MODE
// ========================================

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
pollNanoSPI();
// MAJOR 3.4.1 — CAPTURE JUNCTION REFERENCE
meshEkfCaptureJunctionReference();
// MAJOR 3.4.3 — UPDATE TURN PROGRESS
meshEkfUpdateTurnProgress();
meshEkfUpdateOutgoingReference(NANO_MOTION_FORWARD);
// ========================================
// MAJOR 3.3.1.2 — APPLY IR CORRECTION
// ========================================

meshEkfApplyIRMeasurement();
// ========================================
// MAJOR 3.3.2.3 — VERIFIED STATIONARY ZUPT
// ========================================
// ========================================
// LIVE ZUPT CONFIRMATION
// ========================================
// ========================================
// MAJOR 3.3.2.3 — VERIFIED STATIONARY ZUPT
// ========================================

meshEkfApplyVerifiedStationaryZUPT();
// ========================================
// MAJOR 3.3.3 — STATIONARY GYRO BIAS UPDATE
// ========================================

meshEkfApplyVerifiedStationaryGyroBias();
// MAJOR 3.3.4 — LATERAL ACCELERATION UPDATE

meshEkfApplyLateralAccelerationMeasurement();
// ========================================
// STAGE 4 — MOTOR ARMING INTERFACE
// ========================================

updateAutomaticMotorArming();
// MAJOR 4.4 — NORMAL LINE FOLLOWING
updateNormalLineFollowingController();
// ========================================
// STAGE 3 — TRANSMIT DESIRED MOTOR MOTION
// ========================================

sendNanoMotorCommandSPI();
  }
  uint32_t printNowUs = micros();
#if 0
  if (sampleAvailable &&
      (uint32_t)(printNowUs - lastPrintUs) >= PRINT_PERIOD_US) {

    lastPrintUs = printNowUs;




}
#endif
// ========================================
// COMPACT SPI DIAGNOSTICS — 1 Hz
// ========================================

if (
    sampleAvailable &&
    (uint32_t)(printNowUs - lastPrintUs) >= PRINT_PERIOD_US
) {
}
}
