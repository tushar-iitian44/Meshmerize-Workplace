#include <EEPROM.h>
#include <stdint.h>
#include <avr/interrupt.h>
#include <math.h>
#include <float.h>
#include <string.h>
// Set to 1 only for debugging. Serial prints create interrupts that can
// delay the SPI ISR, so keep it 0 when the Uno runs at 1 MHz.
#define SPI_DEBUG 0
// ========================================
// MAJOR 4.1 — TB6612FNG MOTOR CONFIGURATION
// RUNS ON ARDUINO NANO
// ========================================


// Motor driver pins
// ========================================
// MAJOR 4.1 — L298N MOTOR CONFIGURATION
// ========================================

// LEFT MOTOR — CHANNEL A

const uint8_t L298_ENA = 5;
const uint8_t L298_IN1 = 2;
const uint8_t L298_IN2 = 4;


// RIGHT MOTOR — CHANNEL B

const uint8_t L298_ENB = 6;
const uint8_t L298_IN3 = 7;
const uint8_t L298_IN4 = 8;


// Software representation of driver enable.

bool motorDriverEnabled = false;
// ========================================
// MAJOR 4 — LOCAL MOTOR ARMING
// ========================================

bool nanoMotorControlArmed = false;
// ========================================
// STEP 6 — JUNCTION EXECUTION REQUEST
// ========================================

bool nanoJunctionExecutionStartRequest = false;
// UNO-provided readiness

bool unoControllerReady = false;
bool unoStationaryConfirmed = false;

uint32_t unoControlStatusReceivedAtUs = 0;

const uint32_t UNO_CONTROL_STATUS_TIMEOUT_US =
    50000UL;
// ========================================
// MAJOR 4.2 — PWM CALIBRATION
// ========================================

const uint8_t MOTOR_PWM_MAX = 255;

const uint8_t LEFT_MOTOR_START_PWM = 160;
const uint8_t RIGHT_MOTOR_START_PWM = 160;

const uint8_t LEFT_MOTOR_TRIM = 100;
const uint8_t RIGHT_MOTOR_TRIM = 100;


// ========================================
// MAJOR 4.3 — DIFFERENTIAL DRIVE LIMITS
// ========================================

// Maintain the same geometry as UNO.

const float wheelTrackWidthM = 0.197f;
const float wheelRadiusM = 0.022f;


// Preserve original command limits.

const float MOTOR_COMMAND_MAX_WHEEL_RADPS = 20.0f;

const uint8_t MOTOR_COMMAND_PWM_LIMIT = 120;


// Preserve existing motor polarities.

const int8_t LEFT_MOTOR_POLARITY = 1;
const int8_t RIGHT_MOTOR_POLARITY = 1;
// ========================================
// TEMPORARY TB6612 MOTOR BENCH TEST
// ========================================

const uint8_t MOTOR_BENCH_TEST_PWM = 80;

const uint16_t MOTOR_BENCH_TEST_PULSE_MS = 300;

bool motorBenchTestEnabled = false;
// Require a fresh UNO STOP after manual testing
bool motorRequireFreshStopBeforeRun = false;
bool motorBenchPulseActive = false;

uint32_t motorBenchPulseStartMs = 0;


// Forward declarations

static void startMotorBenchPulse(
    int16_t leftCommand,
    int16_t rightCommand
);

static void stopMotorBenchPulse();

static void updateMotorBenchPulse();
// ========================================
// MAJOR 2 — IR SENSOR CONFIGURATION
// ========================================

// STEP 2.1 — RAW ACQUISITION

#define IR1_PIN A0
#define IR2_PIN A1
#define IR3_PIN A2
#define IR4_PIN A3
#define IR5_PIN A6
#define IR6_PIN A7

const uint8_t IR_SENSOR_COUNT = 6;

uint16_t irRaw[IR_SENSOR_COUNT] = {
    0, 0, 0, 0, 0, 0
};

uint16_t irNormalized[IR_SENSOR_COUNT] = {0};
// ==========================================
// SENSOR HEALTH — ADC RAIL MONITOR
// ==========================================

const uint16_t IR_ADC_LOW_RAIL = 0;
const uint16_t IR_ADC_HIGH_RAIL = 1023;

const uint8_t IR_SENSOR_RAIL_CONFIRM_SAMPLES = 3;

// Consecutive rail observations for each sensor
uint8_t irSensorRailCount[IR_SENSOR_COUNT] = {0};

// One bit per sensor: bit 0 = IR1, bit 5 = IR6
uint8_t irSensorFaultMask = 0;

// Overall raw sensor health
bool irSensorDataHealthy = true;
// ==========================================
// CONFIDENCE COMPONENT 2
// SIGNAL STRENGTH
// ==========================================

// Signal confidence: 0–1000

uint16_t irSignalConfidence = 0;

// Number of sensors detecting sufficient white response

uint8_t irActiveSensorCount = 0;
// ==========================================
// CONFIDENCE COMPONENT 3
// SPATIAL CONSISTENCY
// ==========================================

uint16_t irSpatialConfidence = 0;

uint8_t irActiveColumnCount = 0;

uint8_t irActiveClusterCount = 0;
// Indicates sufficient spatial support
// for accepting the position measurement

bool irPositionSupportValid = false;
// ==========================================
// IR PATTERN AMBIGUITY DETECTION
// ==========================================

bool irPatternAmbiguous = false;
// ==========================================
// CONFIDENCE COMPONENT 4
// CENTRAL-PAIR CONSISTENCY
// ==========================================

uint16_t irCentralPairConfidence = 0;

bool irCentralPairConfidenceValid = false;


// Maximum normalized difference at which
// central-pair confidence reaches zero.
// Initial tuning parameter.

const uint16_t IR_CENTER_PAIR_DIFF_LIMIT = 400;
// ==========================================
// IR CALIBRATION QUALITY
// Range: 0–100
// ==========================================

uint8_t irCalibrationQuality[IR_SENSOR_COUNT] = {0};
// ==========================================
// MAJOR 2 — LINE POSITION ESTIMATION
// ==========================================

// Normalized reading threshold for line activation.
// 0 = Black, 1000 = White.
// Initial value; subject to experimental tuning.

const uint16_t IR_LINE_ACTIVE_THRESHOLD = 400;

// Minimum lateral columns required
// for a trustworthy position measurement

const uint8_t IR_MIN_ACTIVE_COLUMNS = 2;
// Estimated lateral line position.
// Unit: micrometres (um).
// Positive = Right
// Negative = Left

int16_t irLinePositionUm = 0;


// Total effective sensor activation weight

uint16_t irLineTotalWeight = 0;


// Indicates whether a valid position is available

bool irLinePositionValid = false;
// IR3-IR4 longitudinal asymmetry

int16_t irLongitudinalBalanceUm = 0;

// Difference between central sensor readings

int16_t irCenterPairDifference = 0;

// Both central sensors detect white line

bool irCenterPairConfirmed = false;
// ==========================================
// STEP 2.2 — RANGE-BASED CALIBRATION
// ==========================================

const uint16_t IR_CALIBRATION_SAMPLES = 128;

const uint8_t IR_CAPTURE_INTERVAL_MS = 10;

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

    uint16_t blackMin[IR_SENSOR_COUNT];
    uint16_t blackMax[IR_SENSOR_COUNT];

    uint16_t whiteMin[IR_SENSOR_COUNT];
    uint16_t whiteMax[IR_SENSOR_COUNT];

    uint16_t checksum;
};


IRCalibrationRecord irCalibration = {};


// ==========================================
// CALIBRATION STATUS
// ==========================================

bool irCalibrationValid = false;

bool irCalibrationMode = false;

bool irWhiteCaptured = false;

bool irBlackCaptured = false;

// ========================================
// IR SAMPLING SCHEDULER
// ========================================

const uint32_t IR_SAMPLE_PERIOD_US = 10000UL;  // 100 Hz

const uint32_t IR_PRINT_PERIOD_US = 100000UL;  // 10 Hz

uint32_t lastIRSampleUs = 0;

uint32_t lastIRPrintUs = 0;

bool irSampleAvailable = false;
// Temporary functions so this initial sketch can compile.
// ========================================
// SPI COMMUNICATION — NANO SLAVE
// INITIAL LINK TEST
// ========================================

const uint8_t SPI_TEST_PACKET[] = {
    0xA5,
    0x5A,
    0x01,
    0xC3,
    0x3C,
    0x7E
};

const uint8_t SPI_TEST_PACKET_SIZE =
    sizeof(SPI_TEST_PACKET);
const uint8_t SPI_REQUEST_BYTE = 0xA5;

volatile uint8_t spiTxIndex = 0;
volatile bool spiSendingPacket = false;
volatile bool spiTxFrameComplete = false;
// ==========================================
// MAJOR 2.8 — UNO COMMAND RECEPTION
// ==========================================

const uint8_t SPI_COMMAND_FRAME_SIZE = 10;
const uint8_t SPI_COMMAND_PACKET_HEADER = 0xC3;

// ==========================================
// UNO -> NANO COMMAND TYPES
// ==========================================

enum SPICommandType : uint8_t {

    SPI_CMD_NONE = 0,

    SPI_CMD_EVENT_RECEIVED = 1,

    SPI_CMD_EXECUTION_ACCEPTED = 2,

    SPI_CMD_EXECUTION_STARTED = 3,

    SPI_CMD_EXECUTION_COMPLETED = 4,

    SPI_CMD_COMPLETION_ACKNOWLEDGED = 5,

    SPI_CMD_MOTION_STATUS_UPDATE = 6
};
enum SPIExecutionStatus : uint8_t {

    SPI_EXECUTION_NONE = 0,
    SPI_EXECUTION_ACCEPTED = 1,
    SPI_EXECUTION_RUNNING = 2,
    SPI_EXECUTION_COMPLETED = 3,
    SPI_EXECUTION_FAILED = 4
};

enum SPIMotionStatus : uint8_t {

    SPI_MOTION_UNKNOWN = 0,
    SPI_MOTION_STOPPED = 1,
    SPI_MOTION_FORWARD = 2,
    SPI_MOTION_REVERSE = 3,
    SPI_MOTION_TURNING = 4,
    SPI_MOTION_RECOVERING = 5
};

// ==========================================
// DEAD-END RECOVERY COMMAND FLAGS
// ==========================================
const uint8_t SPI_RECOVERY_HANDOFF = 0x01;
const uint8_t SPI_RECOVERY_RELEASE = 0x00;
// UNO -> NANO COMMAND BYTE 8

const uint8_t SPI_CMD_FLAG_CONTROLLER_READY = 0x08;
const uint8_t SPI_CMD_FLAG_STATIONARY = 0x10;
// ==========================================
// COMMAND FRAME BYTE OFFSETS
// ==========================================

enum SPICommandByte : uint8_t {

    SPI_CMD_BYTE_HEADER = 0,
    SPI_CMD_BYTE_VERSION = 1,
    SPI_CMD_BYTE_SEQUENCE = 2,
    SPI_CMD_BYTE_TYPE = 3,

    SPI_CMD_BYTE_JUNCTION_ID_LOW = 4,
    SPI_CMD_BYTE_JUNCTION_ID_HIGH = 5,

    SPI_CMD_BYTE_EXECUTION_STATUS = 6,
    SPI_CMD_BYTE_MOTION_STATUS = 7,

    SPI_CMD_BYTE_FLAGS = 8,
    SPI_CMD_BYTE_CRC = 9
};
const uint8_t SPI_COMMAND_CRC_INDEX =
    SPI_COMMAND_FRAME_SIZE - 1;
volatile uint8_t spiRxCommandBuffer[
    SPI_COMMAND_FRAME_SIZE
] = {};

volatile uint8_t spiRxIndex = 0;

volatile uint8_t spiRxFrameLength = 0;

volatile bool spiCommandFrameReady = false;

volatile bool spiRxOverflow = false;
volatile bool spiRxAccepting = false;
volatile bool spiRxTransactionComplete = false;
// ========================================
// STAGE 3 — MOTOR COMMAND SPI RECEIVER
// ========================================


// Dedicated motor request byte

const uint8_t SPI_MOTOR_REQUEST_BYTE = 0xA6;


// Motor packet definition


static_assert(
    sizeof(float) == 4,
    "Motor SPI requires 32-bit float"
);
// ========================================
// A6 MOTION-STATE PROTOCOL V3
// UNO -> NANO
// COMPACT ESTIMATOR-ONLY PACKET
// ========================================
// ========================================
// A6 MOTION-STATE PROTOCOL V3
// UNO -> NANO
// COMPACT ESTIMATOR-ONLY PACKET
// ========================================

enum NanoMotionProtocolV3 : uint8_t {

    NANO_MOTION_HEADER_V3 = 0xD7,
    NANO_MOTION_VERSION_V3 = 3,

    NANO_MOTION_PACKET_SIZE_V3 = 30,
    NANO_MOTION_CRC_INDEX_V3 = 29
};


enum NanoMotionByteV3 : uint8_t {

    NANO_MOTION_V3_BYTE_HEADER = 0,
    NANO_MOTION_V3_BYTE_VERSION = 1,
    NANO_MOTION_V3_BYTE_SEQUENCE = 2,

    NANO_MOTION_V3_BYTE_ESTIMATOR_FLAGS = 3,
    NANO_MOTION_V3_BYTE_VELOCITY_FLAGS = 4,

    NANO_MOTION_V3_BYTE_EY = 5,
    NANO_MOTION_V3_BYTE_EPSI = 9,
    NANO_MOTION_V3_BYTE_YAW_RATE = 13,

    NANO_MOTION_V3_BYTE_VERIFIED_VELOCITY = 17,

    NANO_MOTION_V3_BYTE_LEFT_WHEEL_RADPS = 21,
    NANO_MOTION_V3_BYTE_RIGHT_WHEEL_RADPS = 25,

    NANO_MOTION_V3_BYTE_CRC = 29
};


enum NanoMotionEstimatorFlagsV3 : uint8_t {

    NANO_MOTION_V3_ESTIMATOR_VALID = 0x01,

    NANO_MOTION_V3_VERIFIED_VELOCITY_VALID = 0x40,

    NANO_MOTION_V3_ESTIMATOR_DEGRADED = 0x80
};


enum NanoMotionVelocityFlagsV3 : uint8_t {

    NANO_MOTION_V3_WHEEL_VELOCITY_VALID = 0x01,

    NANO_MOTION_V3_ESTIMATORS_AGREE = 0x02,

    NANO_MOTION_V3_INS_VALID = 0x04,

    NANO_MOTION_V3_EKF_VALID = 0x08
};
// ========================================
// A5 TELEMETRY BYTE OFFSETS — V2
// ========================================

enum NanoA5TelemetryByteV2 : uint8_t {

    NANO_A5_BYTE_REQUEST_FLAGS = 16,
    NANO_A5_BYTE_ACK_SEQUENCE = 17,
    NANO_A5_BYTE_CRC = 18,

    NANO_A5_PACKET_SIZE_V2 = 19,
};

// Motor command modes




// ========================================
// MOTOR PACKET RECEIVE BUFFER
// ========================================
// Shared A6 receive buffer.
// Supports 13-byte D6 and 30-byte D7 V3 frames.

volatile uint8_t spiMotorRxBuffer[
    NANO_MOTION_PACKET_SIZE_V3
] = {};

volatile uint8_t spiMotorRxIndex = 0;
volatile uint8_t spiMotorExpectedPacketSize = 0;

volatile bool spiMotionStateFrameReady = false;

volatile bool spiMotorRxOverflow = false;
// ========================================
// UNO MOTION STATE — DECODED V2 DATA
// ========================================

// ========================================
// UNO MOTION STATE — DECODED V3 DATA
// ========================================

struct UnoMotionStateV3 {

    uint8_t sequence;

    uint8_t estimatorFlags;

    uint8_t velocityFlags;

    float lateralErrorM;

    float headingErrorRad;

    float correctedYawRateRadps;

    float verifiedForwardVelocityMps;

    float leftWheelAngularVelocityRadps;

    float rightWheelAngularVelocityRadps;

    uint32_t receivedAtUs;

    bool packetValid;
};

UnoMotionStateV3 unoMotionState = {};
// ========================================
// MAJOR 4 — NANO LOCAL MOTION DECISION
// ========================================

struct NanoLineMotionDecision {

    float forwardSpeedMps;
    float desiredYawRateRadps;

    uint8_t executionMotion;

    bool valid;
    bool requestExecutionStart;
};

NanoLineMotionDecision nanoLineDecision = {};
// ========================================
// NANO LOCAL MOTOR OUTPUT WATCHDOG
// ========================================

bool nanoLocalMotorOutputActive = false;

uint32_t nanoLocalMotorLastUpdateUs = 0;

const uint32_t NANO_LOCAL_MOTOR_TIMEOUT_US =
    50000UL;
// Sequence protection

bool unoMotionSequenceInitialized = false;

uint8_t unoMotionLastSequence = 0;

// State freshness limit

const uint32_t UNO_MOTION_TIMEOUT_US = 50000UL;

// Distinguish motor transactions from
// existing telemetry/lifecycle transactions.

volatile bool spiMotorTransactionSelected = false;

volatile bool spiReceivingMotorPacket = false;


// ========================================
// MOTOR COMMAND WATCHDOG
// ========================================




// ========================================
// LAST ACCEPTED MOTOR COMMAND
// ========================================


bool motorCommandRunning = false;



// ========================================
// TEMPORARY IR DATA TRANSMISSION
// ========================================

// Total packet size:
// Header (1) + Sequence (1)
// + Six sensors (12) + Checksum (1)

// ==========================================
// MAJOR 2.8 — TELEMETRY FRAME V1
// ==========================================

const uint8_t SPI_PROTOCOL_VERSION = 2;

const uint8_t SPI_IR_PACKET_SIZE = 19;

const uint8_t SPI_IR_PACKET_HEADER = 0x5A;
// ========================================
// A5 TELEMETRY PROTOCOL V2 — REQUEST FLAGS
// ========================================

enum NanoA5RequestFlagsV2 : uint8_t {

    NANO_A5_ACK_VALID              = 0x01,
    NANO_A5_JUNCTION_START_REQUEST = 0x02,
    NANO_A5_MOTOR_DRIVE_ACTIVE     = 0x04,
    NANO_A5_UTURN_REFERENCE_REQUEST = 0x08,
    NANO_A5_RECOVERY_TURN_RIGHT    = 0x10,
    NANO_A5_OVERRUN_RECOVERY_REQUEST = 0x20,
    NANO_A5_RECOVERY_COMPLETE_REQUEST = 0x40
};

const uint8_t NANO_A5_MOTOR_ARMED = 0x80;
const uint8_t NANO_A5_PROTOCOL_VERSION_V2 = 2;
uint8_t spiLastAcceptedCommandSequence = 0;
bool spiHasAcceptedCommandSequence = false;
// Double transmission buffers
// Two buffers prevent data from being
// modified while SPI is transmitting.

volatile uint8_t spiIrTxBuffer[2][SPI_IR_PACKET_SIZE] = {};

volatile uint8_t spiActiveBuffer = 0;

volatile uint8_t spiSendingBufferIndex = 0;
// ==========================================
// COMBINED IR CONFIDENCE
// ==========================================

uint16_t irCalibrationConfidence = 0;

uint16_t irCombinedConfidence = 0;

// Indicates that a measurement was successfully
// calculated using valid calibration and sensor data.

bool irMeasurementValid = false;
// Packet sequence counter
uint8_t spiSequence = 0;
// ==========================================
// MAJOR 2 — LINE STATE CLASSIFICATION
// ==========================================

enum IRLineState : uint8_t {
    IR_STATE_CALIBRATION_INVALID = 0,
    IR_STATE_LINE_LOST,
    IR_STATE_INSUFFICIENT_SUPPORT,
    IR_STATE_AMBIGUOUS,
    IR_STATE_POSITION_INVALID,
    IR_STATE_CENTERED,
    IR_STATE_LINE_LEFT,
    IR_STATE_LINE_RIGHT,
    IR_STATE_SENSOR_FAULT = 8,
    IR_STATE_LINE_LOSS_PENDING = 9
};

// ==========================================
// ABRUPT LINE-LOSS REJECTION
// ==========================================

const uint8_t IR_LINE_LOSS_CONFIRM_SAMPLES = 3;

uint8_t irConsecutiveLineLossCount = 0;
// Current classified line state
IRLineState irLineState =
    IR_STATE_CALIBRATION_INVALID;
    // ==========================================
// DEAD-END RECOVERY STATE MACHINE
// ==========================================

enum IRDeadEndRecoveryState : uint8_t {

    IR_DEAD_END_IDLE = 0,

    IR_DEAD_END_CONFIRMED,

    IR_DEAD_END_REVERSE_SEARCH,

    IR_DEAD_END_LINE_REACQUIRED,

    IR_DEAD_END_U_TURN,

    IR_DEAD_END_COMPLETE,

    IR_DEAD_END_FAULT
};
IRDeadEndRecoveryState irDeadEndRecoveryState =
    IR_DEAD_END_IDLE;
    // DEAD-END RECOVERY ONLY

bool irDeadEndUturnTurnRight = false;

// Dead-end detection is armed only after
// the robot has successfully tracked a line.

bool irDeadEndDetectionArmed = false;
// Prevent dead-end detection when a junction
// or path event was observed before line loss.

bool irDeadEndRouteEventGuard = false;

// Consecutive valid observations during
// reverse line reacquisition.

uint8_t irDeadEndReacquireCount = 0;
uint8_t irDeadEndLineLossCount = 0;
// Set by Nano-local dead-end U-turn progress logic.
bool nanoDeadEndTurnTargetReachedLocal = false;
// ========================================
// NANO-LOCAL DEAD-END U-TURN PROGRESS
// ========================================

struct NanoDeadEndTurnProgress {

    float requiredTurnRad;

    float accumulatedTurnRad;

    float remainingTurnRad;

    float previousYawRateRadps;

    uint32_t lastUpdateUs;

    uint8_t lastIntegratedSequence;

    bool sequenceInitialized;

    bool headingReferenceAnchored;
};

NanoDeadEndTurnProgress nanoDeadEndTurnProgress = {};


// ========================================
// DEAD-END RECOVERY TIMING
// ========================================

// Maximum reverse-search duration: 1.5 seconds.
const uint32_t NANO_DEAD_END_REVERSE_TIMEOUT_US =
    500000UL;   // short 0.5 s reverse move before 180-deg U-turn

// Maximum U-turn duration: 10 seconds.
const uint32_t NANO_DEAD_END_UTURN_TIMEOUT_US =
    6000000UL;


// ========================================
// DEAD-END MOTOR COMMANDS
// ========================================

const float NANO_DEAD_END_REVERSE_SPEED_MPS =
    0.09f;

const float NANO_DEAD_END_REVERSE_YAW_DAMPING =
    0.12f;

const float NANO_DEAD_END_REVERSE_MAX_YAW_RATE =
    0.15f;

const float NANO_DEAD_END_UTURN_YAW_RATE_RADPS =
    1.20f;


// ========================================
// DEAD-END RECOVERY TIMERS
// ========================================

uint32_t nanoDeadEndStateStartedUs = 0;

const uint8_t NANO_DEAD_END_COMPLETION_TELEMETRY_FRAMES =
    10;

uint8_t nanoDeadEndCompletionFramesRemaining = 0;
const uint8_t IR_DEAD_END_REACQUIRE_SAMPLES = 3;
    // ==========================================
// MAJOR 2 — ONE-SECOND IR TEMPORAL MEMORY
// ==========================================

// One snapshot every 20 milliseconds
// 50 snapshots = 1 second

const uint8_t IR_HISTORY_LENGTH = 50;

const uint16_t IR_HISTORY_INTERVAL_MS = 20;


// ==========================================
// HISTORY ENTRY
// ==========================================

struct IRHistoryEntry {

    // Position in micrometres
    // Valid measurements only

    int16_t positionUm;

    // Previous classified state

    uint8_t lineState;

    // Compressed confidence: 0–255

    uint8_t confidence;
    uint8_t activeSensorMask;
};


// ==========================================
// CIRCULAR HISTORY BUFFER
// ==========================================

IRHistoryEntry irHistory[IR_HISTORY_LENGTH];


// Current writing position

uint8_t irHistoryWriteIndex = 0;


// Number of populated entries

uint8_t irHistoryCount = 0;


// Last history storage time

uint32_t irHistoryLastStoreMs = 0;
// ==========================================
// TEMPORAL MEMORY — LAST VALID OBSERVATION
// ==========================================

// Last trustworthy line position
int16_t irLastValidPositionUm = 0;

// Last trustworthy line state
uint8_t irLastValidLineState =
    IR_STATE_CALIBRATION_INVALID;

// Original confidence before ageing
uint16_t irLastValidOriginalConfidence = 0;

// Actual timestamp of last valid observation
uint32_t irLastValidTimestampMs = 0;

// Indicates whether a valid observation exists
bool irLastValidObservationStored = false;


// ==========================================
// TEMPORAL MEMORY — RETRIEVAL OUTPUTS
// ==========================================

uint32_t irHistoryLastValidAgeMs = 0;

uint16_t irHistoryOriginalConfidence = 0;

bool irHistoryObservationFresh = false;
// ==========================================
// TEMPORAL MEMORY — RETRIEVED OBSERVATION
// ==========================================

bool irHistoryValidAvailable = false;

int16_t irHistoryLastValidPositionUm = 0;

IRLineState irHistoryLastValidState =
    IR_STATE_CALIBRATION_INVALID;

uint16_t irHistoryLastValidConfidence = 0;


    // Candidate state awaiting confirmation
// ==========================================
// HISTORICAL POSITION TREND ESTIMATION
// ==========================================

const uint8_t IR_TREND_WINDOW_SAMPLES = 10;

const uint8_t IR_TREND_MIN_VALID_SAMPLES = 4;

// Estimated lateral position change per second
float irPositionTrendUmPerSecond = 0.0f;

// Indicates whether trend estimation is reliable
bool irPositionTrendValid = false;

// Number of valid observations used
uint8_t irPositionTrendSampleCount = 0;
IRLineState irCandidateLineState =
    IR_STATE_CALIBRATION_INVALID;

// Number of consecutive matching observations

uint8_t irCandidateStateCount = 0;
// Position deadband

// Initial tolerance: +/- 5 mm
// ==========================================
// LINE-STATE HYSTERESIS PARAMETERS
// ==========================================

// Threshold to enter LEFT or RIGHT state
const int16_t IR_POSITION_ENTER_THRESHOLD_UM = 6500;

// Threshold to return to CENTERED state
const int16_t IR_POSITION_EXIT_THRESHOLD_UM = 3500;

// Consecutive samples required for confirmation
const uint8_t IR_STATE_CONFIRM_SAMPLES = 3;
uint8_t irCurrentSensorMask = 0;
// ==========================================
// MAJOR 2.7 — PATH EVENT CLASSIFICATION
// ==========================================

enum IRPathEvent : uint8_t {

    IR_PATH_EVENT_NONE = 0,

    // Initial pattern: B,W,W,W,W,W
    // Could represent Straight + Right
    // or an approaching sharp-right event.
    IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE,

    // Subsequent pattern: B,B,B,W,B,B
    // Confirms the right-turn event.
    IR_PATH_EVENT_RIGHT_TURN_CONFIRMED,
        // Left branch detection
    IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE = 3,

    IR_PATH_EVENT_LEFT_AVAILABLE_CONFIRMED = 4,
     IR_PATH_EVENT_STRAIGHT_RIGHT_CONFIRMED =5,

};

// Current path event
IRPathEvent irPathEvent = IR_PATH_EVENT_NONE;
// ==========================================
// PATH EVENT CAPTURE AND LATCHING
// ==========================================

// Indicates an event has been confirmed and preserved
bool irPathEventLatched = false;

// Sensor pattern at the moment of confirmation
uint8_t irPathEventCaptureMask = 0;

// Timestamp of the confirmed event
uint32_t irPathEventTimestampUs = 0;
// ==========================================
// PATH EVENT CANDIDATE CONTEXT
// ==========================================

// State immediately before candidate detection
IRLineState irPathCandidateEntryLineState =
    IR_STATE_CALIBRATION_INVALID;

// Original sensor mask that initiated the candidate
uint8_t irPathCandidateStartMask = 0;

// Time at which the candidate was first detected
uint32_t irPathCandidateStartedUs = 0;
// Candidate expiry and re-arming
bool irPathCandidateRearmRequired = false;

uint8_t irPathExpiredCandidateMask = 0;

// Diagnostic: records whether the last candidate expired
bool irPathCandidateTimedOut = false;
// Maximum time allowed for candidate confirmation
// Provisional value; tune after hardware testing.
const uint32_t IR_PATH_CANDIDATE_TIMEOUT_US = 1000000UL;
// ==========================================
// TEMPORAL PATH-PATTERN TRACKING
// ==========================================

// Previous six-sensor activation pattern
uint8_t irPreviousSensorMask = 0;

// Indicates whether a previous pattern exists
bool irPreviousSensorMaskValid = false;
// ==========================================
// PATH EVENT REFERENCE MASKS
// Bit 0 = IR1; Bit 5 = IR6
// ==========================================
// B,W,W,W,W,B
// ==========================================
// MAJOR 2.7 — PATH EVENT REFERENCE MASKS
// Bit 0 = IR1; Bit 5 = IR6
// ==========================================

// Normal centred line: B,W,W,W,W,B
const uint8_t IR_MASK_CENTERED = 0x1E;

// Right-aligned reference patterns:
// W,W,W,W,B,B
const uint8_t IR_MASK_RIGHT_ALIGNED_1 = 0x0F;

// W,W,B,B,B,B
const uint8_t IR_MASK_RIGHT_ALIGNED_2 = 0x03;

// Left-turn candidate: W,W,W,W,W,B
const uint8_t IR_MASK_LEFT_CANDIDATE = 0x1F;

// Straight + Right candidate: B,W,W,W,W,W
const uint8_t IR_MASK_STRAIGHT_RIGHT = 0x3E;

// Shared confirmation pattern: B,B,B,W,B,B
const uint8_t IR_MASK_TURN_CONFIRM = 0x08;

// Full junction candidate: W,W,W,W,W,W
const uint8_t IR_MASK_FULL_JUNCTION = 0x3F;
// ==========================================
// JUNCTION PERCEPTION — SPATIAL EVIDENCE
// ==========================================

bool irLeftLateralEvidence = false;

bool irFrontCenterEvidence = false;

bool irRearCenterEvidence = false;

bool irRightLateralEvidence = false;
enum IRJunctionType : uint8_t {
    IR_JUNCTION_NONE = 0,
    IR_JUNCTION_CORNER,
    IR_JUNCTION_T,
    IR_JUNCTION_CROSS,
    IR_JUNCTION_UNKNOWN
};
// ==========================================
// JUNCTION DETECTION STATE MACHINE
// ==========================================

enum IRJunctionState : uint8_t {

    IR_JUNCTION_STATE_NONE = 0,

    // Shared initial pattern: 0x3F
    IR_JUNCTION_STATE_CANDIDATE,

    // Robot has started slight forward overshoot
    IR_JUNCTION_STATE_OVERRUN,

    // Three healthy all-black observations
    // without straight-line reacquisition
    IR_JUNCTION_STATE_T_CONFIRMED,

    // Straight line reacquired after overshoot
    IR_JUNCTION_STATE_CROSS_CONFIRMED,

    // Final LSRB decision has been preserved
    IR_JUNCTION_STATE_DECISION_LATCHED
};
enum IRJunctionExit : uint8_t {
    IR_JUNCTION_EXIT_NONE     = 0x00,
    IR_JUNCTION_EXIT_LEFT     = 0x01,
    IR_JUNCTION_EXIT_STRAIGHT = 0x02,
    IR_JUNCTION_EXIT_RIGHT    = 0x04
};
IRJunctionType irJunctionType = IR_JUNCTION_NONE;
IRJunctionExit irJunctionSelectedDirection =IR_JUNCTION_EXIT_NONE;
uint8_t irJunctionAvailableExits = IR_JUNCTION_EXIT_NONE;
uint8_t irStraightRightCenteredCount = 0;
// ==========================================
// MAJOR 2.7 — JUNCTION STATE TRACKING
// ==========================================

// Current junction-detection state
IRJunctionState irJunctionState =
    IR_JUNCTION_STATE_NONE;

// Consecutive observations for junction detection
uint8_t irJunctionCandidateCount = 0;

// Consecutive healthy all-black observations
uint8_t irJunctionLineLossCount = 0;

// Consecutive healthy centred-line observations
// after junction overrun begins
uint8_t irJunctionStraightReacquireCount = 0;

// Sensor pattern that initiated junction detection
uint8_t irJunctionCaptureMask = 0;

// Sensor pattern immediately preceding junction detection
uint8_t irJunctionEntryMask = 0;

// Junction candidate detection timestamp
uint32_t irJunctionCandidateStartedUs = 0;

// Start of the slight-overrun observation phase
uint32_t irJunctionOverrunStartedUs = 0;

// Junction confirmation timestamp
uint32_t irJunctionConfirmedAtUs = 0;

// Consecutive observations required for confirmation
const uint8_t IR_JUNCTION_CONFIRM_SAMPLES = 3;
// Maximum lateral offset accepted for
// Cross-junction straight-line reacquisition.

const int16_t IR_JUNCTION_CROSS_REACQUIRE_MAX_OFFSET_UM =12500;
// ==========================================
// MAJOR 2.7 — JUNCTION MEMORY LIFECYCLE
// ==========================================

enum IRJunctionLifecycle : uint8_t {

    IR_JUNCTION_LIFECYCLE_IDLE = 0,

    // Junction has been detected
    IR_JUNCTION_LIFECYCLE_DETECTED,

    // T/Cross topology is being established
    IR_JUNCTION_LIFECYCLE_OVERRUN_OBSERVATION,

    // Junction topology has been confirmed
    IR_JUNCTION_LIFECYCLE_CLASSIFIED,

    // LSRB decision has been stored
    IR_JUNCTION_LIFECYCLE_DECISION_READY,

    // Robot needs to recover the same junction
    IR_JUNCTION_LIFECYCLE_RECOVERY_REQUIRED,

    // Recovery is currently underway
    IR_JUNCTION_LIFECYCLE_RECOVERY_IN_PROGRESS,

    // UNO has started executing the selected turn
    IR_JUNCTION_LIFECYCLE_EXECUTING,

    // Physical turn has completed
    IR_JUNCTION_LIFECYCLE_COMPLETED,

    // UNO has acknowledged completion
    IR_JUNCTION_LIFECYCLE_ACKNOWLEDGED
};

// ==========================================
// JUNCTION MEMORY — EVENT SOURCE
// ==========================================

enum IRJunctionRecordSource : uint8_t {

    IR_JUNCTION_RECORD_SOURCE_NONE = 0,

    // Created by the 0x3F T/Cross classifier
    IR_JUNCTION_RECORD_SOURCE_FULL_JUNCTION,

    // Created by confirmed IRPathEvent
    IR_JUNCTION_RECORD_SOURCE_PATH_EVENT
};
// ==========================================
// ACTIVE JUNCTION MEMORY STRUCTURE
// ==========================================

struct IRJunctionRecord {
    // Source of the stored navigation event
IRJunctionRecordSource source;

// Original confirmed path event, when applicable
IRPathEvent pathEvent;
    // Unique identifier for each junction
    uint16_t junctionId;

    // Sensor context at junction entry
    uint8_t entryMask;

    // Original junction detection pattern
    uint8_t captureMask;

    // Confirmed junction topology
    IRJunctionType junctionType;

    // Confirmed available exits
    uint8_t availableExits;

    // Stored LSRB decision
    IRJunctionExit selectedDirection;

    // Important timestamps
    uint32_t detectedAtUs;
    uint32_t overrunStartedAtUs;
    uint32_t classifiedAtUs;
    uint32_t decisionAtUs;
    uint32_t executionCompletedAtUs;

    // Current lifecycle state
    IRJunctionLifecycle lifecycle;

    // Junction-management flags
    bool active;
    bool recoveryRequired;
    bool turnCommandSent;
    bool turnExecutionComplete;
    bool completionAcknowledged;
};


// ==========================================
// ACTIVE JUNCTION RECORD
// ==========================================

// Only one active junction is maintained at a time.
IRJunctionRecord irActiveJunction = {};
// ==========================================
// MAJOR 4 — NANO LOCAL JUNCTION TURN STATE
// ==========================================

// Turn compensation set to 0 rad to avoid systematic 10-deg overshoot;
// IR-assisted line capture stops the turn cleanly on the outgoing line.
const float NANO_LOCAL_TURN_COMPENSATION_RAD =
    0.0f;

const float NANO_LOCAL_TURN_TOLERANCE_RAD =
    0.05235988f;

// Forward advance after junction detection so the wheel axle reaches
// the intersection center before starting a 90-deg turn.
// Tune 250000-450000 us based on sensor-to-axle distance and speed.
const uint32_t NANO_LOCAL_TURN_PRE_ADVANCE_US =
    150000UL;

// Fraction of nominal turn angle required before IR center sensors
// can snap-complete the turn onto the outgoing line.
const float NANO_LOCAL_TURN_EARLY_IR_CAPTURE_FRAC =
    0.85f;
    // Non-blocking 20 ms halt after turn/U-turn line reacquisition
const uint32_t POST_TURN_HALT_US = 20000UL;
uint32_t postTurnHaltUntilUs = 0;

inline void startPostTurnHalt20ms() {
    postTurnHaltUntilUs = micros() + POST_TURN_HALT_US;
}


// Local turn-state flags.
enum NanoLocalTurnFlags : uint8_t {

    NANO_LOCAL_TURN_REFERENCE_CAPTURED = 0x01,

    NANO_LOCAL_TURN_EXECUTION_STARTED = 0x02,

    NANO_LOCAL_TURN_TARGET_REACHED = 0x04,

    NANO_LOCAL_TURN_OUTGOING_ANCHORED = 0x08
};


// Nano independently maintains junction-turn progress.
struct NanoJunctionTurnProgress {

    uint16_t junctionId;

    uint32_t lastUpdateUs;

    float requiredTurnRad;
float routeAngleRad;
    float accumulatedTurnRad;

    float remainingTurnRad;

    float previousYawRateRadps;

    uint8_t lastIntegratedSequence;

    uint8_t stableOutgoingSamples;

    uint8_t flags;

    bool sequenceInitialized;

    bool preTurnAdvanceDone;

    uint32_t preTurnStartedUs;
};


NanoJunctionTurnProgress nanoJunctionTurn = {};
// ========================================
// NANO-LOCAL LINE HEADING REFERENCE
// ========================================

// Accumulated nominal path-heading reference.
// UNO continues transmitting its original EKF
// heading estimate. Nano converts it locally.

float nanoLineHeadingReferenceOffsetRad = 0.0f;


// ========================================
// COMPLETION TELEMETRY RETENTION
// ========================================

const uint8_t NANO_JUNCTION_COMPLETION_TELEMETRY_FRAMES = 10;

uint8_t nanoJunctionCompletionFramesRemaining = 0;
// Next junction identifier
uint16_t irNextJunctionId = 1;
#if SPI_DEBUG
volatile uint16_t spiIsrCount = 0;
#endif

void acquireIRRaw() {

    irRaw[0] = analogRead(IR1_PIN);

    irRaw[1] = analogRead(IR2_PIN);

    irRaw[2] = analogRead(IR3_PIN);

    irRaw[3] = analogRead(IR4_PIN);

    irRaw[4] = analogRead(IR5_PIN);

    irRaw[5] = analogRead(IR6_PIN);
}
// ==========================================
// UPDATE RAW SENSOR HEALTH
// ==========================================

void updateIRSensorHealth() {

    uint8_t faultMask = 0;

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        bool atElectricalRail =
            (irRaw[i] <= IR_ADC_LOW_RAIL) ||
            (irRaw[i] >= IR_ADC_HIGH_RAIL);

        if (atElectricalRail) {

            if (irSensorRailCount[i] <
                IR_SENSOR_RAIL_CONFIRM_SAMPLES) {

                irSensorRailCount[i]++;
            }
        }

        else {

            // A normal reading resets the consecutive count
            irSensorRailCount[i] = 0;
        }

        if (irSensorRailCount[i] >=
            IR_SENSOR_RAIL_CONFIRM_SAMPLES) {

            faultMask |= (1U << i);
        }
    }

    irSensorFaultMask = faultMask;

    irSensorDataHealthy = (faultMask == 0);
}
// ==========================================
// MAJOR 2 — IR SENSOR NORMALISATION
// Output: 0 (BLACK) to 1000 (WHITE)
// ==========================================

bool normalizeIRReadings() {

    // Calibration must be loaded and valid
    if (!irCalibrationValid) {

        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            irNormalized[i] = 0;
        }

        return false;
    }

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        uint16_t raw = irRaw[i];

        uint16_t whiteMin = irCalibration.whiteMin[i];
        uint16_t whiteMax = irCalibration.whiteMax[i];

        uint16_t blackMin = irCalibration.blackMin[i];
        uint16_t blackMax = irCalibration.blackMax[i];

        uint16_t score = 0;


        // ==================================
        // CASE 1: WHITE ADC < BLACK ADC
        // ==================================

        if (blackMin > whiteMax) {

            if (raw <= whiteMax) {

                score = 1000;
            }

            else if (raw >= blackMin) {

                score = 0;
            }

            else {

                uint32_t numerator =
                    (uint32_t)(blackMin - raw) * 1000UL;

                uint16_t denominator =
                    blackMin - whiteMax;

                score = numerator / denominator;
            }
        }


        // ==================================
        // CASE 2: BLACK ADC < WHITE ADC
        // ==================================

        else if (blackMax < whiteMin) {

            if (raw <= blackMax) {

                score = 0;
            }
            else if (raw >= whiteMin) {

                score = 1000;
            }
            else {
                uint32_t numerator =
                    (uint32_t)(raw - blackMax) * 1000UL;

                uint16_t denominator =
                    whiteMin - blackMax;

                score = numerator / denominator;
            }
        }
        // ==================================
        // INVALID CALIBRATION RANGE
        // ==================================

        else {

            irCalibrationValid = false;

            for (uint8_t j = 0; j < IR_SENSOR_COUNT; j++) {
                irNormalized[j] = 0;
            }

            return false;
        }
        // Store normalized reading
        irNormalized[i] = score;
    }

    return true;
}
// ==========================================
// MAJOR 2 — GEOMETRY-AWARE LINE POSITION
// Uses all six IR sensors
// ==========================================


// ==========================================
// MAJOR 2 — CORRECTED GEOMETRY-AWARE
// LINE POSITION ESTIMATION
// All six sensors included
// IR3 and IR4 treated as one lateral column
// ==========================================

bool estimateIRLinePosition() {

    // Check calibration
    if (!irCalibrationValid) {

        irLinePositionValid = false;
        irLinePositionUm = 0;
        irLineTotalWeight = 0;

        return false;
    }

    // ======================================
    // STEP 1: CALCULATE ACTIVATION WEIGHTS
    // ======================================

    uint16_t w1 = 0;
    uint16_t w2 = 0;
    uint16_t w3 = 0;
    uint16_t w4 = 0;
    uint16_t w5 = 0;
    uint16_t w6 = 0;

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        uint16_t reading = irNormalized[i];

        uint16_t weight = 0;

        if (reading > IR_LINE_ACTIVE_THRESHOLD) {
            weight = reading - IR_LINE_ACTIVE_THRESHOLD;
        }

        switch (i) {

            case 0: w1 = weight; break;
            case 1: w2 = weight; break;
            case 2: w3 = weight; break;
            case 3: w4 = weight; break;
            case 4: w5 = weight; break;
            case 5: w6 = weight; break;
        }
    }

    // ======================================
    // STEP 2: EFFECTIVE LATERAL WEIGHT
    // ======================================

    // IR3 and IR4 occupy the same lateral position.
    // Their average represents the central column.

    // Multiply the other weights by 2 to avoid
    // losing precision through integer averaging.

    uint16_t lateralWeightSum2 =
        2UL * w1 +
        2UL * w2 +
        w3 + w4 +
        2UL * w5 +
        2UL * w6;

    // Separate sum for longitudinal calculations
    const uint16_t allSensorWeight =
        w1 + w2 + w3 + w4 + w5 + w6;

    irLineTotalWeight =
        (lateralWeightSum2 + 1U) / 2U;

    // ======================================
    // STEP 3: CENTRAL SENSOR INFORMATION
    // ======================================

    irCenterPairConfirmed =
        (irNormalized[2] > IR_LINE_ACTIVE_THRESHOLD) &&
        (irNormalized[3] > IR_LINE_ACTIVE_THRESHOLD);

    irCenterPairDifference =
        (int16_t)irNormalized[2] -
        (int16_t)irNormalized[3];

    // ======================================
    // STEP 4: VALIDITY CHECK
    // ======================================

    if (lateralWeightSum2 == 0 ||
        allSensorWeight == 0) {

        irLinePositionValid = false;

        irLinePositionUm = 0;
        irLongitudinalBalanceUm = 0;

        return false;
    }

    // ======================================
    // STEP 5: LATERAL WEIGHTED CENTROID
    // ======================================

    // Coordinates in micrometres:
    //
    // IR1 = -25000
    // IR2 = -12500
    // IR3 =      0
    // IR4 =      0
    // IR5 = +12500
    // IR6 = +25000

    int32_t lateralSum2 = 0;

    lateralSum2 -= 50000L * w1;
    lateralSum2 -= 25000L * w2;

    // IR3 and IR4 contribute zero to lateral numerator.

    lateralSum2 += 25000L * w5;
    lateralSum2 += 50000L * w6;

    irLinePositionUm =
        (int16_t)(lateralSum2 /
                  (int32_t)lateralWeightSum2);

    // ======================================
    // STEP 6: LONGITUDINAL ASYMMETRY
    // ======================================

    // IR3: +6250 um
    // IR4: -6250 um
    //
    // Other sensors: 0 um longitudinal offset

    int32_t longitudinalSum =
        6250L * ((int32_t)w3 - (int32_t)w4);

    irLongitudinalBalanceUm =
        (int16_t)(longitudinalSum /
                  (int32_t)allSensorWeight);

    // ======================================
    // STEP 7: VALID ESTIMATE
    // ======================================

    irLinePositionValid = true;

    return true;
}

// ==========================================
// CONFIDENCE COMPONENT 2
// SIGNAL-STRENGTH CONFIDENCE
// ==========================================

bool calculateIRSignalConfidence() {

    // Reset previous results
    irSignalConfidence = 0;
    irActiveSensorCount = 0;

    // Require valid calibration and position
    if (!irCalibrationValid ||
        !irLinePositionValid) {

        return false;
    }

    uint32_t totalActivation = 0;

    // Available activation range:
    // 1000 - 400 = 600

    const uint16_t maxActivation =
        1000U - IR_LINE_ACTIVE_THRESHOLD;


    // ======================================
    // CALCULATE ACTIVE SENSOR STRENGTH
    // ======================================

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        uint16_t reading = irNormalized[i];

        if (reading > IR_LINE_ACTIVE_THRESHOLD) {

            uint16_t activation =
                reading - IR_LINE_ACTIVE_THRESHOLD;

            totalActivation += activation;

            irActiveSensorCount++;
        }
    }


    // ======================================
    // NO ACTIVE SENSORS
    // ======================================

    if (irActiveSensorCount == 0) {

        return false;
    }


    // ======================================
    // CALCULATE AVERAGE ACTIVATION
    // ======================================

    uint32_t averageActivation =
        totalActivation / irActiveSensorCount;


    // ======================================
    // CONVERT TO 0–1000 CONFIDENCE
    // ======================================

    uint32_t score =
        (averageActivation * 1000UL) /
        maxActivation;


    // Clamp output
    if (score > 1000) {
        score = 1000;
    }

    irSignalConfidence = (uint16_t)score;

    return true;
}

// ==========================================
// CONFIDENCE COMPONENT 3
// SPATIAL-CONSISTENCY CONFIDENCE
// ==========================================


// ==========================================
// CONFIDENCE COMPONENT 3
// SPATIAL CONSISTENCY + MINIMUM SUPPORT
// ==========================================

bool calculateIRSpatialConfidence() {

    // Reset previous results
    irSpatialConfidence = 0;
    irActiveColumnCount = 0;
    irActiveClusterCount = 0;
    irPositionSupportValid = false;

    // Require valid calibration and position
    if (!irCalibrationValid ||
        !irLinePositionValid) {

        return false;
    }

    // ======================================
    // STEP 1: DEFINE FIVE LATERAL COLUMNS
    // ======================================

    bool activeColumns[5] = {

        irNormalized[0] > IR_LINE_ACTIVE_THRESHOLD,

        irNormalized[1] > IR_LINE_ACTIVE_THRESHOLD,

        (irNormalized[2] > IR_LINE_ACTIVE_THRESHOLD ||
         irNormalized[3] > IR_LINE_ACTIVE_THRESHOLD),

        irNormalized[4] > IR_LINE_ACTIVE_THRESHOLD,

        irNormalized[5] > IR_LINE_ACTIVE_THRESHOLD
    };

    // ======================================
    // STEP 2: COUNT COLUMNS AND CLUSTERS
    // ======================================

    bool previousActive = false;

    for (uint8_t i = 0; i < 5; i++) {

        if (activeColumns[i]) {

            irActiveColumnCount++;

            if (!previousActive) {
                irActiveClusterCount++;
            }

            previousActive = true;
        }
        else {
            previousActive = false;
        }
    }

    // ======================================
    // STEP 3: CHECK MINIMUM SUPPORT
    // ======================================

    if (irActiveColumnCount == 0) {
        return false;
    }

    irPositionSupportValid =
        (irActiveColumnCount >= IR_MIN_ACTIVE_COLUMNS);

    // ======================================
    // STEP 4: COLUMN SUPPORT SCORE
    // ======================================

    uint16_t supportScore =

        (irActiveColumnCount >= 3)

        ? 1000

        : ((uint32_t)irActiveColumnCount * 1000UL) / 3;

    // ======================================
    // STEP 5: SPATIAL CONTINUITY SCORE
    // ======================================

    uint16_t continuityScore = 0;

    if (irActiveClusterCount == 1) {
        continuityScore = 1000;
    }
    else if (irActiveClusterCount == 2) {
        continuityScore = 350;
    }
    else {
        continuityScore = 0;
    }

    // ======================================
    // STEP 6: COMBINED SPATIAL SCORE
    // ======================================

    uint32_t finalScore =
        ((uint32_t)supportScore * continuityScore) / 1000UL;

    if (finalScore > 1000) {
        finalScore = 1000;
    }

    irSpatialConfidence = (uint16_t)finalScore;

    return true;
}

// ==========================================
// STEP 6 — IR PATTERN AMBIGUITY DETECTION
// ==========================================

void detectIRPatternAmbiguity() {

    // Reset previous result
    irPatternAmbiguous = false;

    // Require valid calibration and position
    if (!irCalibrationValid ||
        !irLinePositionValid) {

        return;
    }

    // No active columns
    if (irActiveColumnCount == 0) {
        return;
    }

    // CONDITION 1:
    // Multiple separated detection regions

    if (irActiveClusterCount >= 2) {

        irPatternAmbiguous = true;
        return;
    }

    // CONDITION 2:
    // Entire five-column array activated.
    // Possible broad white region or junction.

    if (irActiveColumnCount == 5) {

        irPatternAmbiguous = true;
        return;
    }
}

// ==========================================
// CONFIDENCE COMPONENT 4
// CENTRAL-PAIR CONSISTENCY
// ==========================================

bool calculateIRCentralPairConfidence() {

    // Reset previous results

    irCentralPairConfidence = 0;
    irCentralPairConfidenceValid = false;


    // ======================================
    // STEP 1: CHECK CALIBRATION AND POSITION
    // ======================================

    if (!irCalibrationValid ||
        !irLinePositionValid) {

        return false;
    }


    // ======================================
    // STEP 2: CHECK INDIVIDUAL CENTRAL SENSORS
    // ======================================

    bool ir3Active =
        irNormalized[2] > IR_LINE_ACTIVE_THRESHOLD;

    bool ir4Active =
        irNormalized[3] > IR_LINE_ACTIVE_THRESHOLD;


    // Neither sensor detects the line.
    // No central-pair information is available.

    if (!ir3Active && !ir4Active) {

        return false;
    }

    irCentralPairConfidenceValid = true;


    // ======================================
    // STEP 3: CHECK ACTIVATION AGREEMENT
    // ======================================

    // Only one sensor detecting the line indicates
    // central-pair disagreement.

    if (ir3Active != ir4Active) {

        irCentralPairConfidence = 0;

        return true;
    }


    // ======================================
    // STEP 4: CALCULATE ABSOLUTE DIFFERENCE
    // ======================================

    int16_t signedDifference =
        (int16_t)irNormalized[2] -
        (int16_t)irNormalized[3];

    uint16_t difference =
        (signedDifference >= 0)
        ? (uint16_t)signedDifference
        : (uint16_t)(-signedDifference);


    // ======================================
    // STEP 5: CALCULATE CONFIDENCE
    // ======================================

    if (difference >= IR_CENTER_PAIR_DIFF_LIMIT) {

        irCentralPairConfidence = 0;
    }

    else {

        uint32_t score =
            ((uint32_t)(
                IR_CENTER_PAIR_DIFF_LIMIT - difference
            ) * 1000UL) /
            IR_CENTER_PAIR_DIFF_LIMIT;

        irCentralPairConfidence =
            (uint16_t)score;
    }

    return true;
}

// ==========================================
// CONFIDENCE COMPONENT 1
// COMBINED SENSOR CALIBRATION QUALITY
// ==========================================

bool calculateIRCalibrationConfidence() {

    irCalibrationConfidence = 0;

    if (!irCalibrationValid ||
        !irLinePositionValid) {

        return false;
    }

    uint32_t weightedQualitySum = 0;
    uint32_t totalActiveWeight = 0;

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        if (irNormalized[i] > IR_LINE_ACTIVE_THRESHOLD) {

            uint16_t activation =
                irNormalized[i] - IR_LINE_ACTIVE_THRESHOLD;

            weightedQualitySum +=
                (uint32_t)activation * irCalibrationQuality[i];

            totalActiveWeight += activation;
        }
    }

    if (totalActiveWeight == 0) {
        return false;
    }

    // Individual quality: 0–100
    // Combined quality: 0–1000

    uint32_t score =
        (weightedQualitySum * 10UL) / totalActiveWeight;

    if (score > 1000) {
        score = 1000;
    }

    irCalibrationConfidence = (uint16_t)score;

    return true;
}


// ==========================================
// FINAL COMBINED IR CONFIDENCE
// ==========================================

bool calculateIRCombinedConfidence() {

    irCombinedConfidence = 0;
    irMeasurementValid = false;
// Do not accept measurements from a faulty sensor array.
    if (!irSensorDataHealthy) {
      return false;
    }
    // Require valid calibration and position
    if (!irCalibrationValid ||
        !irLinePositionValid ||
        irActiveSensorCount == 0 ||
        irActiveColumnCount == 0) {

        return false;
    }

    // Equal weighting of three independent components

    uint32_t confidenceSum =
        (uint32_t)irCalibrationConfidence +
        (uint32_t)irSignalConfidence +
        (uint32_t)irSpatialConfidence;

    irCombinedConfidence =
        (uint16_t)((confidenceSum + 1UL) / 3UL);
// Reject ambiguous line-position observations
// ==========================================
// FINAL POSITION MEASUREMENT VALIDATION
// ==========================================

// Reject insufficient spatial support
if (!irPositionSupportValid) {

    irMeasurementValid = false;

    return false;
}


// Reject ambiguous sensor patterns
if (irPatternAmbiguous) {

    irMeasurementValid = false;

    return false;
}


// All validity conditions satisfied
irMeasurementValid = true;

return true;
}

// ==========================================
// MAJOR 2 — STEP 2
// IR LINE-STATE CLASSIFICATION
// ==========================================


// ==========================================
// MAJOR 2 — STEP 5
// HYSTERESIS + TEMPORAL CONFIRMATION
// ==========================================

IRLineState classifyIRLineState() {

    IRLineState candidateState;


    // ======================================
    // 1. IMMEDIATE SAFETY CONDITIONS
    // ======================================

    // Do not delay critical invalid states.

    // ======================================
// 1. IMMEDIATE SAFETY CONDITIONS
// ======================================

if (!irCalibrationValid) {

    candidateState = IR_STATE_CALIBRATION_INVALID;
}

else if (!irSensorDataHealthy) {

    // Sensor faults must never be interpreted as line loss.
    candidateState = IR_STATE_SENSOR_FAULT;
}

else if (irActiveColumnCount == 0) {

    // Count consecutive healthy all-black observations.
    if (irConsecutiveLineLossCount <
        IR_LINE_LOSS_CONFIRM_SAMPLES) {

        irConsecutiveLineLossCount++;
    }

    if (irConsecutiveLineLossCount >=
        IR_LINE_LOSS_CONFIRM_SAMPLES) {

        candidateState = IR_STATE_LINE_LOST;
    }

    else {

        candidateState = IR_STATE_LINE_LOSS_PENDING;
    }
}

else {

    // Any detected line support breaks the consecutive-loss sequence.
    irConsecutiveLineLossCount = 0;

    if (irPatternAmbiguous) {

        candidateState = IR_STATE_AMBIGUOUS;
    }

    else if (!irPositionSupportValid) {

        candidateState = IR_STATE_INSUFFICIENT_SUPPORT;
    }

    else if (!irLinePositionValid ||
             !irMeasurementValid) {

        candidateState = IR_STATE_POSITION_INVALID;
    }
    else {

        // ==================================
        // 2. APPLY HYSTERESIS
        // ==================================

        int16_t position = irLinePositionUm;

        // Currently tracking left side
        if (irLineState == IR_STATE_LINE_LEFT) {

            if (position > IR_POSITION_ENTER_THRESHOLD_UM) {
                candidateState = IR_STATE_LINE_RIGHT;
            }

            else if (position > -IR_POSITION_EXIT_THRESHOLD_UM) {
                candidateState = IR_STATE_CENTERED;
            }

            else {
                candidateState = IR_STATE_LINE_LEFT;
            }
        }

        // Currently tracking right side
        else if (irLineState == IR_STATE_LINE_RIGHT) {

            if (position < -IR_POSITION_ENTER_THRESHOLD_UM) {
                candidateState = IR_STATE_LINE_LEFT;
            }

            else if (position < IR_POSITION_EXIT_THRESHOLD_UM) {
                candidateState = IR_STATE_CENTERED;
            }

            else {
                candidateState = IR_STATE_LINE_RIGHT;
            }
        }

        // Initial state or currently centered
        else {

            if (position < -IR_POSITION_ENTER_THRESHOLD_UM) {
                candidateState = IR_STATE_LINE_LEFT;
            }

            else if (position > IR_POSITION_ENTER_THRESHOLD_UM) {
                candidateState = IR_STATE_LINE_RIGHT;
            }

            else {
                candidateState = IR_STATE_CENTERED;
            }
        }
    }
    }

    // ======================================
    // 3. IMMEDIATE INVALID-STATE TRANSITION
    // ======================================

    if (candidateState == IR_STATE_CALIBRATION_INVALID ||
        candidateState == IR_STATE_SENSOR_FAULT ||
        candidateState == IR_STATE_LINE_LOSS_PENDING ||
        candidateState == IR_STATE_SENSOR_FAULT ||
        candidateState == IR_STATE_LINE_LOST ||
        candidateState == IR_STATE_AMBIGUOUS ||
        candidateState == IR_STATE_INSUFFICIENT_SUPPORT ||
        candidateState == IR_STATE_POSITION_INVALID) {

        irLineState = candidateState;

        irCandidateLineState = candidateState;
        irCandidateStateCount = 0;

        return irLineState;
    }


    // ======================================
    // 4. TEMPORAL CONFIRMATION
    // ======================================

    // Candidate already matches current state
    if (candidateState == irLineState) {

        irCandidateLineState = candidateState;
        irCandidateStateCount = 0;

        return irLineState;
    }

    // A new candidate state has appeared
    if (candidateState != irCandidateLineState) {

        irCandidateLineState = candidateState;
        irCandidateStateCount = 1;
    }

    else {

        if (irCandidateStateCount < 255) {
            irCandidateStateCount++;
        }
    }


    // ======================================
    // 5. CONFIRM STATE TRANSITION
    // ======================================

    if (irCandidateStateCount >= IR_STATE_CONFIRM_SAMPLES) {

        irLineState = candidateState;

        irCandidateStateCount = 0;
    }

    return irLineState;
}
// ==========================================
// MAJOR 3.4 — STABLE OUTGOING LINE REACQUISITION
// ==========================================


// ==========================================
// DEAD-END DETECTION
// STEP 2 — THREE-SAMPLE CONFIRMATION
// ==========================================


void updateIRDeadEndDetection(bool sampleHealthy) {

    // Do not detect another dead end while
    // a previous recovery is unfinished.
    if (irDeadEndRecoveryState != IR_DEAD_END_IDLE) {
        return;
    }

    // ==========================================
    // 1. CHECK WHETHER A ROUTE EVENT WAS OBSERVED
    // ==========================================

    bool routeEventActive =
        irActiveJunction.active ||
        irJunctionState != IR_JUNCTION_STATE_NONE ||
        irJunctionCandidateCount > 0 ||
        irPathEvent != IR_PATH_EVENT_NONE ||
        irPathEventLatched ||
        irPathCandidateRearmRequired;

    // A junction or path event takes priority.
    if (routeEventActive) {

        irDeadEndRouteEventGuard = true;

        irDeadEndDetectionArmed = false;

        irDeadEndLineLossCount = 0;

        return;
    }

    // ==========================================
    // 2. INVALID SENSOR OBSERVATION
    // ==========================================

    if (!sampleHealthy) {

        irDeadEndLineLossCount = 0;

        return;
    }

    // ==========================================
    // 3. CHECK RELIABLE LINE TRACKING
    // ==========================================

    bool stableLineObservation =
        irCurrentSensorMask != 0x00 &&
        irMeasurementValid &&
        irLinePositionValid &&
        irPositionSupportValid &&
        !irPatternAmbiguous &&
        (
            irLineState == IR_STATE_CENTERED ||
            irLineState == IR_STATE_LINE_LEFT ||
            irLineState == IR_STATE_LINE_RIGHT
        );

    // ==========================================
    // 4. RELEASE PREVIOUS ROUTE-EVENT GUARD
    // ==========================================

    // After a route event, detection can only
    // re-arm after stable line tracking resumes.

    if (irDeadEndRouteEventGuard) {

        if (stableLineObservation) {

            irDeadEndRouteEventGuard = false;

            irDeadEndDetectionArmed = true;

            irDeadEndLineLossCount = 0;
        }

        return;
    }

    // ==========================================
    // 5. ARM DETECTION AFTER NORMAL LINE TRACKING
    // ==========================================

    if (stableLineObservation) {

        irDeadEndDetectionArmed = true;
    }

    if (!irDeadEndDetectionArmed) {

        return;
    }

    // ==========================================
    // 6. CONFIRM GENUINE LINE LOSS
    // ==========================================

    if (
        irCurrentSensorMask == 0x00 &&
        irLineState == IR_STATE_LINE_LOST
    ) {

        if (irDeadEndLineLossCount < 3) {

            irDeadEndLineLossCount++;
        }

        if (irDeadEndLineLossCount >= 3) {

            irDeadEndRecoveryState =
                IR_DEAD_END_CONFIRMED;

            irDeadEndDetectionArmed = false;

            irDeadEndLineLossCount = 0;
        }
    }

    else {

        // Any detected line interrupts the sequence.
        irDeadEndLineLossCount = 0;
    }
}

// ==========================================
// DEAD-END RECOVERY
// STEP 3 — REVERSE SEARCH AND REACQUISITION
// ==========================================
// ==========================================
// DEAD-END FORCE QUIT
// Used by every dead-end timeout instead of FAULT.
// Ends recovery, then normal line following takes over
// and reacts to whatever the sensors see.
// ==========================================
const uint32_t NANO_DEAD_END_UTURN_ANCHOR_TIMEOUT_US = 1000000UL;  // after target reached, wait max 1 s for the line

void forceCompleteDeadEndRecovery(const __FlashStringHelper* reason) {
    // Keep the heading reference consistent with the rotation actually done.
    if (!nanoDeadEndTurnProgress.headingReferenceAnchored) {
        nanoLineHeadingReferenceOffsetRad =
            nanoWrapAngleRad(
                nanoLineHeadingReferenceOffsetRad +
                nanoDeadEndTurnProgress.accumulatedTurnRad
            );
        nanoDeadEndTurnProgress.headingReferenceAnchored = true;
    }

    irDeadEndRecoveryState = IR_DEAD_END_COMPLETE;
    nanoDeadEndCompletionFramesRemaining =
        NANO_DEAD_END_COMPLETION_TELEMETRY_FRAMES;
    irDeadEndReacquireCount = 0;
    irDeadEndLineLossCount = 0;
    irDeadEndDetectionArmed = false;
    irDeadEndRouteEventGuard = true;   // re-arms once the line is tracked stably

    Serial.print(F("DEAD END FORCE QUIT: "));
    Serial.println(reason);
}
// ==========================================
// DEAD-END RECOVERY
// STEP 7 — REVERSE SEARCH, U-TURN
// AND REACQUISITION
// ==========================================

void updateIRDeadEndReacquisition(bool sampleHealthy) {

    uint32_t nowUs = micros();

    // ======================================
    // 1. DEAD END CONFIRMED
    // NANO TAKES CONTROL LOCALLY
    // ======================================

    if (
        irDeadEndRecoveryState ==
        IR_DEAD_END_CONFIRMED
    ) {

        irDeadEndReacquireCount = 0;

        nanoDeadEndTurnTargetReachedLocal = false;

        nanoDeadEndTurnProgress = {};

        nanoDeadEndCompletionFramesRemaining = 0;

        nanoDeadEndStateStartedUs = nowUs;

        irDeadEndDetectionArmed = false;

        // No UNO recovery authorization required.

        irDeadEndRecoveryState =
            IR_DEAD_END_REVERSE_SEARCH;

        return;
    }


    // ======================================
    // 2. REVERSE SEARCH
    // ======================================

    if (
        irDeadEndRecoveryState ==
        IR_DEAD_END_REVERSE_SEARCH
    ) {

        // If reverse search times out without seeing the line, proceed
        // into the 180-deg U-turn (if estimator is valid) so the robot
        // can sweep back onto the line instead of stalling in FAULT.

        if (
            (uint32_t)(
                nowUs - nanoDeadEndStateStartedUs
            ) >= NANO_DEAD_END_REVERSE_TIMEOUT_US
        ) {

            irDeadEndReacquireCount = 0;

            if (
                unoMotionState.packetValid &&
                (unoMotionState.estimatorFlags & NANO_MOTION_V3_ESTIMATOR_VALID) &&
                (uint32_t)(nowUs - unoMotionState.receivedAtUs) < UNO_MOTION_TIMEOUT_US &&
                motorIsFiniteFloat(unoMotionState.correctedYawRateRadps)
            ) {
                float requiredTurn =
                    irDeadEndUturnTurnRight ? -3.14159265f : 3.14159265f;

                nanoDeadEndTurnProgress.requiredTurnRad = requiredTurn;
                nanoDeadEndTurnProgress.accumulatedTurnRad = 0.0f;
                nanoDeadEndTurnProgress.remainingTurnRad = requiredTurn;
                nanoDeadEndTurnProgress.previousYawRateRadps =
                    unoMotionState.correctedYawRateRadps;
                nanoDeadEndTurnProgress.lastUpdateUs =
                    unoMotionState.receivedAtUs;
                nanoDeadEndTurnProgress.lastIntegratedSequence =
                    unoMotionState.sequence;
                nanoDeadEndTurnProgress.sequenceInitialized = true;
                nanoDeadEndTurnProgress.headingReferenceAnchored = false;

                nanoDeadEndTurnTargetReachedLocal = false;
                nanoDeadEndStateStartedUs = nowUs;
                irDeadEndRecoveryState = IR_DEAD_END_U_TURN;
            }
            else {
                forceCompleteDeadEndRecovery(F("reverse timeout, no estimator"));
            }

            return;
        }


        if (!sampleHealthy) {

            irDeadEndReacquireCount = 0;

            return;
        }


        // A valid line must be supported by
        // reliable IR measurements.

        bool validLineReacquired =

            irCurrentSensorMask != 0x00 &&

            irLinePositionValid &&

            irMeasurementValid &&

            irPositionSupportValid &&

            !irPatternAmbiguous &&

            irCombinedConfidence >= 124U &&

            (
                irLineState == IR_STATE_CENTERED ||
                irLineState == IR_STATE_LINE_LEFT ||
                irLineState == IR_STATE_LINE_RIGHT
            );


        if (validLineReacquired) {

            if (
                irDeadEndReacquireCount <
                IR_DEAD_END_REACQUIRE_SAMPLES
            ) {

                irDeadEndReacquireCount++;
            }


            // Three consecutive valid observations.

            if (
                irDeadEndReacquireCount >=
                IR_DEAD_END_REACQUIRE_SAMPLES
            ) {

                irDeadEndRecoveryState =
                    IR_DEAD_END_LINE_REACQUIRED;

                irDeadEndReacquireCount = 0;
            }
        }

        else {

            irDeadEndReacquireCount = 0;
        }

        return;
    }


    // ======================================
    // 3. LINE REACQUIRED — CAPTURE U-TURN
    // REFERENCE LOCALLY ON NANO
    // ======================================

    if (
        irDeadEndRecoveryState ==
        IR_DEAD_END_LINE_REACQUIRED
    ) {

        if (!sampleHealthy) {
            return;
        }


        // Recheck that the line is still present.

        bool lineStillValid =

            irCurrentSensorMask != 0x00 &&

            irLinePositionValid &&

            irMeasurementValid &&

            irPositionSupportValid &&

            !irPatternAmbiguous &&

            irCombinedConfidence >= 124U &&

            (
                irLineState == IR_STATE_CENTERED ||
                irLineState == IR_STATE_LINE_LEFT ||
                irLineState == IR_STATE_LINE_RIGHT
            );

        if (!lineStillValid) {

            irDeadEndRecoveryState =
                IR_DEAD_END_REVERSE_SEARCH;

            irDeadEndReacquireCount = 0;

            nanoDeadEndStateStartedUs = nowUs;

            return;
        }


        // Require fresh UNO yaw-rate estimation.

        if (
            !unoMotionState.packetValid ||

            !(unoMotionState.estimatorFlags &
              NANO_MOTION_V3_ESTIMATOR_VALID) ||

            (uint32_t)(
                nowUs - unoMotionState.receivedAtUs
            ) >= UNO_MOTION_TIMEOUT_US ||

            !motorIsFiniteFloat(
                unoMotionState.correctedYawRateRadps
            )
        ) {
            return;
        }


        // Existing direction convention:
        // left = +PI, right = -PI.

        float requiredTurn =

            irDeadEndUturnTurnRight
            ? -3.14159265f
            :  3.14159265f;


        nanoDeadEndTurnProgress.requiredTurnRad =
            requiredTurn;

        nanoDeadEndTurnProgress.accumulatedTurnRad =
            0.0f;

        nanoDeadEndTurnProgress.remainingTurnRad =
            requiredTurn;

        nanoDeadEndTurnProgress.previousYawRateRadps =
            unoMotionState.correctedYawRateRadps;

        nanoDeadEndTurnProgress.lastUpdateUs =
            unoMotionState.receivedAtUs;

        nanoDeadEndTurnProgress.lastIntegratedSequence =
            unoMotionState.sequence;

        nanoDeadEndTurnProgress.sequenceInitialized =
            true;

        nanoDeadEndTurnProgress.headingReferenceAnchored =
            false;


        nanoDeadEndTurnTargetReachedLocal = false;

        irDeadEndReacquireCount = 0;

        nanoDeadEndStateStartedUs = nowUs;

        // No UNO reference-capture request is needed.

        irDeadEndRecoveryState =
            IR_DEAD_END_U_TURN;

        return;
    }


    // ======================================
    // 4. U-TURN COMPLETION
    // ======================================

    if (
        irDeadEndRecoveryState ==
        IR_DEAD_END_U_TURN
    ) {

        // U-turn safety timeout: force quit, do not fault.
        if (
            (uint32_t)(
                nowUs - nanoDeadEndStateStartedUs
            ) >= NANO_DEAD_END_UTURN_TIMEOUT_US
        ) {
            forceCompleteDeadEndRecovery(F("U-turn timeout"));
            return;
        }

        // Completion timeout: turn target reached but the line never
        // became stable within 1 s -> stop waiting and continue.
        static uint32_t uturnReachedSinceUs = 0;
        if (nanoDeadEndTurnTargetReachedLocal) {
            if (uturnReachedSinceUs == 0) {
                uturnReachedSinceUs = (nowUs == 0) ? 1 : nowUs;
            }
            else if ((uint32_t)(nowUs - uturnReachedSinceUs) >=
                     NANO_DEAD_END_UTURN_ANCHOR_TIMEOUT_US) {
                uturnReachedSinceUs = 0;
                forceCompleteDeadEndRecovery(F("U-turn completion timeout"));
                return;
            }
        }
        else {
            uturnReachedSinceUs = 0;
        }
        if (!sampleHealthy) {

            irDeadEndReacquireCount = 0;

            return;
        }


        // Do not complete until Nano has
        // locally reached the 180-degree target.

        if (!nanoDeadEndTurnTargetReachedLocal) {

            irDeadEndReacquireCount = 0;

            return;
        }


        // Require stable line reacquisition.

        bool stableLine =

            irCurrentSensorMask != 0x00 &&

            irLinePositionValid &&

            irMeasurementValid &&

            irPositionSupportValid &&

            !irPatternAmbiguous &&

            irCombinedConfidence >= 124U &&

            (
                irLineState == IR_STATE_CENTERED ||
                irLineState == IR_STATE_LINE_LEFT ||
                irLineState == IR_STATE_LINE_RIGHT
            );


        if (stableLine) {

            if (
                irDeadEndReacquireCount <
                IR_DEAD_END_REACQUIRE_SAMPLES
            ) {

                irDeadEndReacquireCount++;
            }


            if (
                irDeadEndReacquireCount >=
                IR_DEAD_END_REACQUIRE_SAMPLES
            ) {

                // Anchor the new path heading exactly once.

                if (
                    !nanoDeadEndTurnProgress.headingReferenceAnchored
                ) {

                    nanoLineHeadingReferenceOffsetRad =
                        nanoWrapAngleRad(
                            nanoLineHeadingReferenceOffsetRad +
                            nanoDeadEndTurnProgress.requiredTurnRad
                        );

                    nanoDeadEndTurnProgress.headingReferenceAnchored =
                        true;
                }


                irDeadEndRecoveryState =
                    IR_DEAD_END_COMPLETE;

                nanoDeadEndCompletionFramesRemaining =
                    NANO_DEAD_END_COMPLETION_TELEMETRY_FRAMES;

                irDeadEndDetectionArmed = false;

                irDeadEndRouteEventGuard = true;

                irDeadEndReacquireCount = 0;

                startPostTurnHalt20ms();

                return;
            }
        }

        else {

            irDeadEndReacquireCount = 0;
        }

        return;
    }


    // ======================================
    // 5. COMPLETE / FAULT / IDLE
    // NO FURTHER REACQUISITION ACTION
    // ======================================

}


// ==========================================
// MAJOR 2.7 — PATH EVENT TRANSITION
// CANDIDATE DETECTION AND CONFIRMATION
// ==========================================

// ==========================================
// MAJOR 2.7 — PATH EVENT TRANSITION
// CANDIDATE PRESERVATION AND CONFIRMATION
// ==========================================

void updateIRPathEvent(bool sampleHealthy) {

    static uint8_t irPathTurnConfirmCount = 0;

    // Do not overwrite an already confirmed event
    if (irPathEventLatched) {
        irPathTurnConfirmCount = 0;
        return;
    }

    uint32_t currentTimeUs = micros();

    // ======================================
    // 1. CANDIDATE TIMEOUT
    // ======================================

    bool candidateActive =
        (irPathEvent == IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE) ||
        (irPathEvent == IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE);

    if (candidateActive &&
    (uint32_t)(currentTimeUs - irPathCandidateStartedUs)
    >= IR_PATH_CANDIDATE_TIMEOUT_US) {

    // Preserve the identity of the expired candidate
    irPathExpiredCandidateMask =
        irPathCandidateStartMask;

    // Prevent immediate re-detection of the same pattern
    irPathCandidateRearmRequired = true;

    // Record timeout for diagnostics
    irPathCandidateTimedOut = true;

    // Clear the active candidate
    irPathEvent = IR_PATH_EVENT_NONE;

    irPathCandidateEntryLineState =
        IR_STATE_CALIBRATION_INVALID;

    irPathCandidateStartMask = 0;

    irPathCandidateStartedUs = 0;
}

    // ======================================
    // 2. SENSOR HEALTH VALIDATION
    // ======================================

    if (!sampleHealthy) {
    if (irPathEvent ==
       IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE) {

    irStraightRightCenteredCount = 0;
}
        // Do not confirm an event using invalid data.
        // Preserve an existing candidate until timeout.
        irPreviousSensorMaskValid = false;

        return;
    }

    uint8_t currentMask = irCurrentSensorMask;
// ======================================
// CANDIDATE RE-ARMING
// ======================================

if (irPathCandidateRearmRequired &&
    currentMask != irPathExpiredCandidateMask) {

    // Sensor pattern has changed.
    // Allow a new candidate to be detected.

    irPathCandidateRearmRequired = false;

    irPathExpiredCandidateMask = 0;
}
    bool previousMaskAvailable =
        irPreviousSensorMaskValid;

    uint8_t previousMask = irPreviousSensorMask;

    // Establish previous-mask reference if necessary
    if (!previousMaskAvailable) {

        irPreviousSensorMask = currentMask;
        irPreviousSensorMaskValid = true;
    }

    // ======================================
    // 3. DETECT INITIAL CANDIDATES
    // ======================================

    if (irPathEvent == IR_PATH_EVENT_NONE &&
        previousMaskAvailable &&
        !irPathCandidateRearmRequired) {

        // LEFT TURN CANDIDATE
        // Current pattern: W,W,W,W,W,B (allow any valid tracked state)

        if ((irLineState == IR_STATE_CENTERED ||
             irLineState == IR_STATE_LINE_LEFT ||
             irLineState == IR_STATE_LINE_RIGHT) &&
            currentMask == IR_MASK_LEFT_CANDIDATE) {

            irPathEvent =
                IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE;

            irPathCandidateEntryLineState =
                irLineState;

            irPathCandidateStartMask =
                currentMask;

            irPathCandidateStartedUs =
                currentTimeUs;

            irPathTurnConfirmCount = 0;
        }

        // STRAIGHT + RIGHT CANDIDATE
        // Current pattern: B,W,W,W,W,W

        else if (
            currentMask == IR_MASK_STRAIGHT_RIGHT 
        ) {

            irPathEvent =
                IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE;

            irPathCandidateEntryLineState =
                irLineState;

            irPathCandidateStartMask =
                currentMask;

            irPathCandidateStartedUs =
                currentTimeUs;
            irStraightRightCenteredCount = 0;
            irPathTurnConfirmCount = 0;
        }
    }

    // ======================================
    // 4. CONFIRM LEFT TURN (2-sample debounce)
    // ======================================

    if (irPathEvent ==
        IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE) {

        if (currentMask == IR_MASK_TURN_CONFIRM || currentMask == 0x00) {

            if (irPathTurnConfirmCount < 2) {
                irPathTurnConfirmCount++;
            }

            if (irPathTurnConfirmCount >= 2) {
                irPathEvent =
                    IR_PATH_EVENT_LEFT_AVAILABLE_CONFIRMED;

                irPathEventLatched = true;

                irPathEventCaptureMask = currentMask;

                irPathEventTimestampUs = currentTimeUs;

                irPathTurnConfirmCount = 0;
            }
        }
        else {
            irPathTurnConfirmCount = 0;
        }

        // IMPORTANT:
        // Other intermediate masks do not cancel
        // the candidate. Timeout handles cancellation.
    }

    // ======================================
    // 5. RESOLVE STRAIGHT + RIGHT CANDIDATE
    // ======================================

else if (
    irPathEvent ==
    IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE
) {

    // Outcome A: Right-turn confirmation (2-sample debounce)
    if (currentMask == IR_MASK_TURN_CONFIRM || currentMask == 0x00) {

        irStraightRightCenteredCount = 0;

        if (irPathTurnConfirmCount < 2) {
            irPathTurnConfirmCount++;
        }

        if (irPathTurnConfirmCount >= 2) {
            irPathEvent =
                IR_PATH_EVENT_RIGHT_TURN_CONFIRMED;

            irPathEventLatched = true;

            irPathEventCaptureMask = currentMask;

            irPathEventTimestampUs = currentTimeUs;

            irPathTurnConfirmCount = 0;
        }
    }

    // Outcome B: Straight path reacquired
    else if (currentMask == IR_MASK_CENTERED) {

        irPathTurnConfirmCount = 0;

        if (irStraightRightCenteredCount <
            IR_STATE_CONFIRM_SAMPLES) {

            irStraightRightCenteredCount++;
        }

        if (irStraightRightCenteredCount >=
            IR_STATE_CONFIRM_SAMPLES) {

            irPathEvent =
                IR_PATH_EVENT_STRAIGHT_RIGHT_CONFIRMED;

            irPathEventLatched = true;

            irPathEventCaptureMask = currentMask;

            irPathEventTimestampUs = currentTimeUs;
        }
    }

    // Reset consecutive centred observations
    else {
        irStraightRightCenteredCount = 0;
        irPathTurnConfirmCount = 0;
    }
}
    // ======================================
    // 6. UPDATE PREVIOUS SENSOR MASK
    // ======================================

    irPreviousSensorMask = currentMask;

    irPreviousSensorMaskValid = true;
}
// ==========================================
// MAJOR 2.7 — SHARED JUNCTION DETECTION
// ==========================================

void updateIRJunctionCandidate(bool sampleHealthy) {
    // ==========================================
// TRANSITION: CANDIDATE -> OVERRUN
// ==========================================

if (irJunctionState == IR_JUNCTION_STATE_CANDIDATE) {

    irJunctionState = IR_JUNCTION_STATE_OVERRUN;

    // Record the beginning of overrun observation
    irJunctionOverrunStartedUs = micros();

    // Update active junction memory
    irActiveJunction.overrunStartedAtUs =
        irJunctionOverrunStartedUs;

    irActiveJunction.lifecycle =
        IR_JUNCTION_LIFECYCLE_OVERRUN_OBSERVATION;

    // Clear both confirmation counters
    irJunctionLineLossCount = 0;
    irJunctionStraightReacquireCount = 0;

    return;
}
// ==========================================
// STEP 5 — T / CROSS JUNCTION CONFIRMATION
// ==========================================

if (irJunctionState == IR_JUNCTION_STATE_OVERRUN) {

    // Invalid observations cannot confirm either junction
    if (!sampleHealthy) {

        irJunctionLineLossCount = 0;
        irJunctionStraightReacquireCount = 0;

        return;
    }

    uint8_t currentMask = irCurrentSensorMask;

    // --------------------------------------
    // T-JUNCTION: THREE CONSECUTIVE 0x00
    // --------------------------------------

    if (currentMask == 0x00) {

        irJunctionStraightReacquireCount = 0;

        if (irJunctionLineLossCount <
            IR_JUNCTION_CONFIRM_SAMPLES) {

            irJunctionLineLossCount++;
        }

        if (irJunctionLineLossCount >=
            IR_JUNCTION_CONFIRM_SAMPLES) {

            irJunctionState =
                IR_JUNCTION_STATE_T_CONFIRMED;
        }

        return;
    }

    // --------------------------------------
    // CROSS-JUNCTION: THREE CONSECUTIVE 0x1E
    // --------------------------------------

  if (
    irLinePositionValid &&
    irMeasurementValid &&
    irLinePositionUm >=
        -IR_JUNCTION_CROSS_REACQUIRE_MAX_OFFSET_UM &&
    irLinePositionUm <=
        IR_JUNCTION_CROSS_REACQUIRE_MAX_OFFSET_UM
) {
        irJunctionLineLossCount = 0;

        if (irJunctionStraightReacquireCount <
            IR_JUNCTION_CONFIRM_SAMPLES) {

            irJunctionStraightReacquireCount++;
        }

        if (irJunctionStraightReacquireCount >=
            IR_JUNCTION_CONFIRM_SAMPLES) {

            irJunctionState =
                IR_JUNCTION_STATE_CROSS_CONFIRMED;
        }

        return;
    }

    // Any other healthy pattern interrupts both sequences
    irJunctionLineLossCount = 0;
    irJunctionStraightReacquireCount = 0;

    return;
}

    // Do not overwrite an existing junction state
    if (irJunctionState != IR_JUNCTION_STATE_NONE) {
        return;
    }
// ==========================================
// PROTECT ACTIVE JUNCTION MEMORY
// ==========================================

// Do not create a new junction record while
// an earlier navigation event is unfinished.

if (irActiveJunction.active) {
    return;
}
    // Reject unhealthy observations
    if (!sampleHealthy) {

        irJunctionCandidateCount = 0;
        irJunctionCaptureMask = 0;
        irJunctionEntryMask = 0;
        irJunctionCandidateStartedUs = 0;

        return;
    }

    uint8_t currentMask = irCurrentSensorMask;

    // ======================================
    // DETECT SHARED FULL-JUNCTION PATTERN
    // ======================================

    if (currentMask == IR_MASK_FULL_JUNCTION) {

        // Capture context on the first observation
        if (irJunctionCandidateCount == 0) {

            irJunctionCaptureMask = currentMask;

            irJunctionEntryMask =
                irPreviousSensorMaskValid
                    ? irPreviousSensorMask
                    : 0;

            irJunctionCandidateStartedUs = micros();
        }

        // Count consecutive healthy observations
        if (irJunctionCandidateCount <
            IR_JUNCTION_CONFIRM_SAMPLES) {

            irJunctionCandidateCount++;
        }

        // Confirm the shared junction candidate
        
            if (irJunctionCandidateCount >=
    IR_JUNCTION_CONFIRM_SAMPLES) {

    // ======================================
    // CREATE NEW JUNCTION MEMORY RECORD
    // ======================================

    // Assign a unique junction ID
    irActiveJunction.junctionId =
        irNextJunctionId;
        irActiveJunction.source =
    IR_JUNCTION_RECORD_SOURCE_FULL_JUNCTION;

irActiveJunction.pathEvent =
    IR_PATH_EVENT_NONE;
    irNextJunctionId++;

    // Prevent ID zero after integer overflow
    if (irNextJunctionId == 0) {
        irNextJunctionId = 1;
    }

    // Store incoming and detection context
    irActiveJunction.entryMask =
        irJunctionEntryMask;

    irActiveJunction.captureMask =
        irJunctionCaptureMask;

    // Classification is not yet complete
    irActiveJunction.junctionType =
        IR_JUNCTION_UNKNOWN;

    irActiveJunction.availableExits =
        IR_JUNCTION_EXIT_NONE;

    irActiveJunction.selectedDirection =
        IR_JUNCTION_EXIT_NONE;

    // Record timestamps
    irActiveJunction.detectedAtUs =
        irJunctionCandidateStartedUs;

    irActiveJunction.overrunStartedAtUs = 0;
    irActiveJunction.classifiedAtUs = 0;
    irActiveJunction.decisionAtUs = 0;
    irActiveJunction.executionCompletedAtUs = 0;

    // Initial lifecycle state
    irActiveJunction.lifecycle =
        IR_JUNCTION_LIFECYCLE_DETECTED;

    irActiveJunction.active = true;

    // Initialise execution and recovery flags
    irActiveJunction.recoveryRequired = false;
    irActiveJunction.turnCommandSent = false;
    irActiveJunction.turnExecutionComplete = false;
    irActiveJunction.completionAcknowledged = false;

    // ======================================
    // RESET GLOBAL JUNCTION DECISION DATA
    // ======================================

    irJunctionAvailableExits =
        IR_JUNCTION_EXIT_NONE;

    irJunctionType =
        IR_JUNCTION_UNKNOWN;

    irJunctionSelectedDirection =
        IR_JUNCTION_EXIT_NONE;

    irJunctionState =
        IR_JUNCTION_STATE_CANDIDATE;
}
    }

    else {

        // Pattern disappeared before confirmation
        irJunctionCandidateCount = 0;
        irJunctionCaptureMask = 0;
        irJunctionEntryMask = 0;
        irJunctionCandidateStartedUs = 0;
    }
}
void updateIRJunctionAvailableExits() {
// Junction state machine owns exit detection
// once a full-junction candidate is established.

if (irJunctionState != IR_JUNCTION_STATE_NONE) {
    return;
}
    switch (irPathEvent) {

        case IR_PATH_EVENT_LEFT_AVAILABLE_CONFIRMED:
            irJunctionAvailableExits |= IR_JUNCTION_EXIT_LEFT;
            break;

        case IR_PATH_EVENT_RIGHT_TURN_CONFIRMED:
            irJunctionAvailableExits |= IR_JUNCTION_EXIT_RIGHT;
            break;

        case IR_PATH_EVENT_STRAIGHT_RIGHT_CONFIRMED:
            irJunctionAvailableExits |=
                (IR_JUNCTION_EXIT_STRAIGHT |
                 IR_JUNCTION_EXIT_RIGHT);
            break;

        default:
            break;
    }
}
void updateIRJunctionType() {

    uint8_t exits = irJunctionAvailableExits;

    switch (exits) {

        case IR_JUNCTION_EXIT_NONE:
            irJunctionType = IR_JUNCTION_NONE;
            break;

        case IR_JUNCTION_EXIT_LEFT:
        case IR_JUNCTION_EXIT_STRAIGHT:
        case IR_JUNCTION_EXIT_RIGHT:
            irJunctionType = IR_JUNCTION_CORNER;
            break;

        case (IR_JUNCTION_EXIT_LEFT |
              IR_JUNCTION_EXIT_RIGHT):
            irJunctionType = IR_JUNCTION_T;
            break;

        case (IR_JUNCTION_EXIT_LEFT |
              IR_JUNCTION_EXIT_STRAIGHT |
              IR_JUNCTION_EXIT_RIGHT):
            irJunctionType = IR_JUNCTION_CROSS;
            break;
        default:
            irJunctionType = IR_JUNCTION_UNKNOWN;
            break;
    }
}
// ==========================================
// MAJOR 2 — TEMPORAL MEMORY
// STEP 2: STORE IR HISTORY
// ==========================================



// ==========================================
// MAJOR 2 — DUAL-LAYER TEMPORAL MEMORY
// STEP 5B: HISTORY STORAGE
// ==========================================

void storeIRHistory() {

    uint32_t currentTimeMs = millis();

    // Store snapshots every 20 ms
    if ((uint32_t)(currentTimeMs - irHistoryLastStoreMs)
        < IR_HISTORY_INTERVAL_MS) {

        return;
    }

    irHistoryLastStoreMs = currentTimeMs;


    // ======================================
    // LAYER 1: ROLLING HISTORY
    // ======================================

    IRHistoryEntry &entry =
        irHistory[irHistoryWriteIndex];

    // Always record the current state,
    // including LINE_LOST and AMBIGUOUS.

    entry.lineState = (uint8_t)irLineState;
    entry.activeSensorMask = irCurrentSensorMask;

    // Determine whether this is a valid
    // line-position observation.

    bool validTrackingState =
        irMeasurementValid &&
        (
            irLineState == IR_STATE_CENTERED ||
            irLineState == IR_STATE_LINE_LEFT ||
            irLineState == IR_STATE_LINE_RIGHT
        );


    if (validTrackingState) {

        entry.positionUm = irLinePositionUm;

        uint16_t confidence = irCombinedConfidence;

        if (confidence > 1000) {
            confidence = 1000;
        }

        entry.confidence =
            (uint8_t)(
                ((uint32_t)confidence * 255UL + 500UL)
                / 1000UL
            );
    }

    else {

        // Invalid observations remain in history
        // but are not stored as valid positions.

        entry.positionUm = 0;
        entry.confidence = 0;
    }


    // ======================================
    // LAYER 2: LAST VALID OBSERVATION
    // ======================================

    // Update this record ONLY when a new
    // trustworthy line measurement is available.

    if (validTrackingState) {

        irLastValidPositionUm =
            irLinePositionUm;

        irLastValidLineState =
            (uint8_t)irLineState;

        irLastValidOriginalConfidence =
            irCombinedConfidence;

        irLastValidTimestampMs =
            currentTimeMs;

        irLastValidObservationStored = true;
    }


    // ======================================
    // ADVANCE CIRCULAR BUFFER
    // ======================================

    irHistoryWriteIndex++;

    if (irHistoryWriteIndex >= IR_HISTORY_LENGTH) {

        irHistoryWriteIndex = 0;
    }

    if (irHistoryCount < IR_HISTORY_LENGTH) {

        irHistoryCount++;
    }
}// ==========================================
// HISTORICAL POSITION TREND ESTIMATION
// LEAST-SQUARES LINEAR REGRESSION
// ==========================================

void updateIRPositionTrend() {

    // Reset current estimation outputs
    irPositionTrendUmPerSecond = 0.0f;
    irPositionTrendValid = false;
    irPositionTrendSampleCount = 0;

    // Determine how many history slots are available
    uint8_t windowCount = irHistoryCount;

    if (windowCount > IR_TREND_WINDOW_SAMPLES) {
        windowCount = IR_TREND_WINDOW_SAMPLES;
    }

    if (windowCount < IR_TREND_MIN_VALID_SAMPLES) {
        return;
    }

    // Find the most recently written history entry
    uint8_t latestIndex =
        (irHistoryWriteIndex + IR_HISTORY_LENGTH - 1)
        % IR_HISTORY_LENGTH;

    // Find the oldest entry in the selected window
    uint8_t startIndex =
        (latestIndex + IR_HISTORY_LENGTH -
        (windowCount - 1))
        % IR_HISTORY_LENGTH;

    // Regression accumulators
    float sumTimeMs = 0.0f;
    float sumPositionUm = 0.0f;
    float sumTimeSquared = 0.0f;
    float sumTimePosition = 0.0f;

    uint8_t validCount = 0;

    // ======================================
    // COLLECT VALID HISTORICAL OBSERVATIONS
    // ======================================

    for (uint8_t i = 0; i < windowCount; i++) {

        uint8_t index =
            (startIndex + i) % IR_HISTORY_LENGTH;

        IRHistoryEntry &entry = irHistory[index];

        // Accept only valid line-tracking observations
        bool validObservation =
            (
                entry.lineState == IR_STATE_CENTERED ||
                entry.lineState == IR_STATE_LINE_LEFT ||
                entry.lineState == IR_STATE_LINE_RIGHT
            ) &&
            (entry.confidence > 0);

        if (!validObservation) {
            continue;
        }

        // Preserve the original time position of each slot.
        // Invalid observations are skipped, not removed
        // from the time sequence.

        float timeMs =
            ((float)i - (float)(windowCount - 1))
            * (float)IR_HISTORY_INTERVAL_MS;

        float positionUm = (float)entry.positionUm;

        sumTimeMs += timeMs;
        sumPositionUm += positionUm;

        sumTimeSquared += timeMs * timeMs;

        sumTimePosition += timeMs * positionUm;

        validCount++;
    }

    irPositionTrendSampleCount = validCount;

    // Require sufficient valid observations
    if (validCount < IR_TREND_MIN_VALID_SAMPLES) {
        return;
    }

    // ======================================
    // LEAST-SQUARES SLOPE CALCULATION
    // ======================================

    float n = (float)validCount;

    float numerator =
        n * sumTimePosition -
        sumTimeMs * sumPositionUm;

    float denominator =
        n * sumTimeSquared -
        sumTimeMs * sumTimeMs;

    // Prevent division by zero or invalid regression
    if (denominator <= 0.0f) {
        return;
    }

    // Slope is initially in micrometres per millisecond
    float slopeUmPerMs = numerator / denominator;

    // Convert to micrometres per second
    irPositionTrendUmPerSecond =
        slopeUmPerMs * 1000.0f;

    irPositionTrendValid = true;
}
// ==========================================
// MAJOR 2.7 — FINALIZE JUNCTION CLASSIFICATION
// ==========================================

void finalizeIRJunctionClassification() {

    // ======================================
    // T-JUNCTION CONFIRMED
    // ======================================

    if (irJunctionState ==
        IR_JUNCTION_STATE_T_CONFIRMED) {

        irJunctionType = IR_JUNCTION_T;

        // Left + Right; no Straight
        irJunctionAvailableExits =
            IR_JUNCTION_EXIT_LEFT |
            IR_JUNCTION_EXIT_RIGHT;

        irJunctionConfirmedAtUs = micros();
// Store confirmed classification in active memory
irActiveJunction.junctionType =
    irJunctionType;

irActiveJunction.availableExits =
    irJunctionAvailableExits;

irActiveJunction.classifiedAtUs =
    irJunctionConfirmedAtUs;

irActiveJunction.lifecycle =
    IR_JUNCTION_LIFECYCLE_CLASSIFIED;
        irJunctionState =
            IR_JUNCTION_STATE_DECISION_LATCHED;
    }

    // ======================================
    // CROSS-JUNCTION CONFIRMED
    // ======================================

    else if (irJunctionState ==
             IR_JUNCTION_STATE_CROSS_CONFIRMED) {

        irJunctionType = IR_JUNCTION_CROSS;

        // Left + Straight + Right
        irJunctionAvailableExits =
            IR_JUNCTION_EXIT_LEFT |
            IR_JUNCTION_EXIT_STRAIGHT |
            IR_JUNCTION_EXIT_RIGHT;

        irJunctionConfirmedAtUs = micros();
// Store confirmed classification in active memory
irActiveJunction.junctionType =
    irJunctionType;

irActiveJunction.availableExits =
    irJunctionAvailableExits;

irActiveJunction.classifiedAtUs =
    irJunctionConfirmedAtUs;

irActiveJunction.lifecycle =
    IR_JUNCTION_LIFECYCLE_CLASSIFIED;
        irJunctionState =
            IR_JUNCTION_STATE_DECISION_LATCHED;
    }
}
IRJunctionExit selectIRJunctionDirection(uint8_t availableExits) {

    if (availableExits & IR_JUNCTION_EXIT_LEFT) {
        return IR_JUNCTION_EXIT_LEFT;
    }

    if (availableExits & IR_JUNCTION_EXIT_STRAIGHT) {
        return IR_JUNCTION_EXIT_STRAIGHT;
    }

    if (availableExits & IR_JUNCTION_EXIT_RIGHT) {
        return IR_JUNCTION_EXIT_RIGHT;
    }

    return IR_JUNCTION_EXIT_NONE;
}
// ==========================================
// MAJOR 2.7 — STORE CONFIRMED PATH EVENTS
// ==========================================

void captureConfirmedPathEventInJunctionMemory() {

    // Do not overwrite an existing junction record
    if (irActiveJunction.active ||
        irJunctionState != IR_JUNCTION_STATE_NONE) {
        return;
    }

    // Only store confirmed, latched path events
    if (!irPathEventLatched) {
        return;
    }

    uint8_t confirmedExits =
        IR_JUNCTION_EXIT_NONE;

    // ======================================
    // MAP CONFIRMED PATH EVENT TO EXIT MASK
    // ======================================

    switch (irPathEvent) {

        case IR_PATH_EVENT_LEFT_AVAILABLE_CONFIRMED:

            confirmedExits =
                IR_JUNCTION_EXIT_LEFT;
            break;

        case IR_PATH_EVENT_RIGHT_TURN_CONFIRMED:

            confirmedExits =
                IR_JUNCTION_EXIT_RIGHT;
            break;

        case IR_PATH_EVENT_STRAIGHT_RIGHT_CONFIRMED:

            confirmedExits =
                IR_JUNCTION_EXIT_STRAIGHT |
                IR_JUNCTION_EXIT_RIGHT;
            break;

        default:
            return;
    }

    // ======================================
    // CREATE MEMORY RECORD
    // ======================================

    irActiveJunction.junctionId =
        irNextJunctionId++;

    if (irNextJunctionId == 0) {
        irNextJunctionId = 1;
    }

    irActiveJunction.source =
        IR_JUNCTION_RECORD_SOURCE_PATH_EVENT;

    irActiveJunction.pathEvent =
        irPathEvent;

    // Store the pattern that initiated the event
    irActiveJunction.entryMask =
        irPathCandidateStartMask;

    // Store the confirmation pattern
    irActiveJunction.captureMask =
        irPathEventCaptureMask;

    // A path event alone does not establish
    // the complete T/Cross topology.
    irActiveJunction.junctionType =
        IR_JUNCTION_UNKNOWN;

    irActiveJunction.availableExits =
        confirmedExits;

    // Calculate and preserve the LSRB decision
    irActiveJunction.selectedDirection =
        selectIRJunctionDirection(confirmedExits);

    // Preserve event timestamps
    irActiveJunction.detectedAtUs =
        irPathCandidateStartedUs;

    irActiveJunction.overrunStartedAtUs = 0;

    irActiveJunction.classifiedAtUs =
        irPathEventTimestampUs;

    irActiveJunction.decisionAtUs = micros();

    irActiveJunction.executionCompletedAtUs = 0;

    // Decision is ready for the UNO
    irActiveJunction.lifecycle =
        IR_JUNCTION_LIFECYCLE_DECISION_READY;

    irActiveJunction.active = true;

    irActiveJunction.recoveryRequired = false;
    irActiveJunction.turnCommandSent = false;
    irActiveJunction.turnExecutionComplete = false;
    irActiveJunction.completionAcknowledged = false;

    // Synchronise global decision outputs
    irJunctionAvailableExits = confirmedExits;

    irJunctionSelectedDirection =
        irActiveJunction.selectedDirection;

    irJunctionType = IR_JUNCTION_UNKNOWN;
}
// ==========================================
// JUNCTION OVERRUN RECOVERY
// STEP 1 — DETECT AND LATCH RECOVERY REQUEST
// ==========================================

void updateIRJunctionRecoveryRequest(bool sampleHealthy) {

    // Ignore unhealthy observations
    if (!sampleHealthy) {
        return;
    }

    // A valid active junction record is required
    if (!irActiveJunction.active) {
        return;
    }

    // Recovery is only allowed after the decision is ready
    if (
        irActiveJunction.lifecycle !=
        IR_JUNCTION_LIFECYCLE_DECISION_READY
    ) {
        return;
    }

    // Do not issue the same recovery request repeatedly
    if (irActiveJunction.recoveryRequired) {
        return;
    }

    // Confirm actual line loss
    if (
        irCurrentSensorMask == 0x00 &&
        irLineState == IR_STATE_LINE_LOST
    ) {

        irActiveJunction.recoveryRequired = true;

        irActiveJunction.lifecycle =
            IR_JUNCTION_LIFECYCLE_RECOVERY_REQUIRED;
    }
}

// ==========================================
// MAJOR 2 — TEMPORAL MEMORY
// STEP 3: RETRIEVE LAST VALID OBSERVATION
// ==========================================


// ==========================================
// MAJOR 2 — DUAL-LAYER TEMPORAL MEMORY
// STEP 5C: LAST VALID OBSERVATION RETRIEVAL
// NO FIXED ONE-SECOND EXPIRY
// ==========================================

bool retrieveLastValidIRObservation() {

    // Reset retrieval outputs

    irHistoryValidAvailable = false;

    irHistoryObservationFresh = false;

    irHistoryLastValidPositionUm = 0;

    irHistoryLastValidState =
        IR_STATE_CALIBRATION_INVALID;

    irHistoryLastValidConfidence = 0;

    irHistoryOriginalConfidence = 0;

    irHistoryLastValidAgeMs = 0;


    // ======================================
    // CHECK WHETHER VALID HISTORY EXISTS
    // ======================================

    if (!irLastValidObservationStored) {

        return false;
    }


    // ======================================
    // RETRIEVE ORIGINAL OBSERVATION
    // ======================================

    irHistoryLastValidPositionUm =
        irLastValidPositionUm;

    irHistoryLastValidState =
        (IRLineState)irLastValidLineState;

    irHistoryOriginalConfidence =
        irLastValidOriginalConfidence;


    // ======================================
    // CALCULATE ACTUAL OBSERVATION AGE
    // ======================================

    uint32_t currentTimeMs = millis();

    irHistoryLastValidAgeMs =
        (uint32_t)(
            currentTimeMs -
            irLastValidTimestampMs
        );


    // ======================================
    // CONFIDENCE DECAY
    // ======================================

    // Confidence decreases gradually.
    // The historical observation is NOT deleted.

    uint32_t decayDenominator;

    if (irHistoryLastValidAgeMs >
        (UINT32_MAX - 1000UL)) {

        decayDenominator = UINT32_MAX;
    }

    else {

        decayDenominator =
            1000UL + irHistoryLastValidAgeMs;
    }

    uint32_t decayedConfidence =
        ((uint32_t)irHistoryOriginalConfidence *
         1000UL) / decayDenominator;


    // Preserve a minimum nonzero score while
    // the original observation remains stored.

    if (irHistoryOriginalConfidence > 0 &&
        decayedConfidence == 0) {

        decayedConfidence = 1;
    }

    if (decayedConfidence > 1000) {

        decayedConfidence = 1000;
    }

    irHistoryLastValidConfidence =
        (uint16_t)decayedConfidence;


    // ======================================
    // CLASSIFY OBSERVATION FRESHNESS
    // ======================================

    irHistoryObservationFresh =
        (irHistoryLastValidAgeMs <= 200UL);


    // A record remains available regardless
    // of its age.

    irHistoryValidAvailable = true;

    return true;
}


// ==========================================
// MAJOR 2 — STEP 2.2A
// CALIBRATION VALIDATION FUNCTIONS
// ==========================================

// ========================================
// PREPARE IR DATA FOR SPI TRANSMISSION
// ========================================


// ==========================================
// CRC-8/ATM — POLYNOMIAL 0x07
// ==========================================

uint8_t calculateSPIcrc8(
    const volatile uint8_t *data,
    uint8_t length
) {

    uint8_t crc = 0;

    for (uint8_t i = 0; i < length; i++) {

        crc ^= data[i];

        for (uint8_t bit = 0; bit < 8; bit++) {

            if (crc & 0x80) {
                crc = (uint8_t)((crc << 1) ^ 0x07);
            }
            else {
                crc = (uint8_t)(crc << 1);
            }
        }
    }

    return crc;
}

// ==========================================
// VALIDATE UNO COMMAND FRAME
// ==========================================


bool validateSPICommandFrame() {

    if (
        !spiCommandFrameReady ||
        !spiRxTransactionComplete
    ) {
        return false;
    }

    if (
        spiRxOverflow ||
        spiRxFrameLength != SPI_COMMAND_FRAME_SIZE
    ) {
        return false;
    }

    const volatile uint8_t *frame =
        spiRxCommandBuffer;

    // 1. Header validation
    if (frame[SPI_CMD_BYTE_HEADER] !=
        SPI_COMMAND_PACKET_HEADER) {
        return false;
    }

    // 2. Protocol version
    if (frame[SPI_CMD_BYTE_VERSION] !=
        SPI_PROTOCOL_VERSION) {
        return false;
    }

    // 3. CRC validation
    uint8_t calculatedCRC = calculateSPIcrc8(
        frame,
        SPI_CMD_BYTE_CRC
    );

    if (calculatedCRC != frame[SPI_CMD_BYTE_CRC]) {
        return false;
    }

    // 4. Command type validation
    if (
        frame[SPI_CMD_BYTE_TYPE] >
        SPI_CMD_MOTION_STATUS_UPDATE
    ) {
        return false;
    }

    // 5. Execution status validation
    if (
        frame[SPI_CMD_BYTE_EXECUTION_STATUS] >
        SPI_EXECUTION_FAILED
    ) {
        return false;
    }

    // 6. Motion status validation
    if (
        frame[SPI_CMD_BYTE_MOTION_STATUS] >
        SPI_MOTION_RECOVERING
    ) {
        return false;
    }

    // 7. Reserved flag-bit validation
    if (frame[SPI_CMD_BYTE_FLAGS] & 0xE6U) {
        return false;
    }

    // 8. Reserved-byte validation
    

    return true;
}

// ==========================================
// PROCESS VALIDATED COMMAND FRAME
// ==========================================

void processReceivedSPICommandFrame() {

    if (!spiRxTransactionComplete) {
        return;
    }

    if (validateSPICommandFrame()) {

        uint8_t incomingSequence =
            spiRxCommandBuffer[SPI_CMD_BYTE_SEQUENCE];

        uint8_t incomingType =
            spiRxCommandBuffer[SPI_CMD_BYTE_TYPE];
        // ========================================
// UNO STATUS UPDATE — A5 COMMAND BYTE 8
// ========================================
// ========================================
// UNO STATUS UPDATE — BYTE 8
// ========================================

// Process status from every valid frame,
// including commands awaiting acknowledgement.

uint8_t flags =
    spiRxCommandBuffer[SPI_CMD_BYTE_FLAGS];

unoControllerReady =
    (flags & SPI_CMD_FLAG_CONTROLLER_READY) != 0;

unoStationaryConfirmed =
    (flags & SPI_CMD_FLAG_STATIONARY) != 0;

unoControlStatusReceivedAtUs = micros();
        uint16_t incomingJunctionId =
            (uint16_t)spiRxCommandBuffer[
                SPI_CMD_BYTE_JUNCTION_ID_LOW
            ] |
            ((uint16_t)spiRxCommandBuffer[
                SPI_CMD_BYTE_JUNCTION_ID_HIGH
            ] << 8);

        bool sequenceIsNew = !spiHasAcceptedCommandSequence;

        if (spiHasAcceptedCommandSequence) {

            uint8_t difference =
                incomingSequence -
                spiLastAcceptedCommandSequence;

            sequenceIsNew =
                (difference > 0 && difference < 128);
        }

        // Process only new commands.
        // Duplicate and stale commands are ignored.

        if (sequenceIsNew) {

            bool commandHandled = false;

            // ----------------------------------
            // COMMAND 0: IDLE
            // ----------------------------------

            if (incomingType == SPI_CMD_NONE) {

                if (
                    incomingJunctionId == 0 &&
                    spiRxCommandBuffer[
                        SPI_CMD_BYTE_EXECUTION_STATUS
                    ] == SPI_EXECUTION_NONE &&
                    spiRxCommandBuffer[
                        SPI_CMD_BYTE_MOTION_STATUS
                    ] == SPI_MOTION_UNKNOWN &&
                    (
    spiRxCommandBuffer[SPI_CMD_BYTE_FLAGS] &
    0xE7U
) == 0
                ) {
                    commandHandled = true;
                }
            }

            // ----------------------------------
            // COMMAND 1: EVENT RECEIVED
            // ----------------------------------

            else if (
                incomingType == SPI_CMD_EVENT_RECEIVED
            ) {

                if (
                    incomingJunctionId != 0 &&
                    spiRxCommandBuffer[
                        SPI_CMD_BYTE_EXECUTION_STATUS
                    ] == SPI_EXECUTION_NONE &&
                    spiRxCommandBuffer[
                        SPI_CMD_BYTE_MOTION_STATUS
                    ] == SPI_MOTION_UNKNOWN &&
                    (
    spiRxCommandBuffer[SPI_CMD_BYTE_FLAGS] &
    0xE7U
) == 0 &&
                    irActiveJunction.active &&
                    incomingJunctionId ==
                        irActiveJunction.junctionId
                ) {

                    // UNO has received this junction.
                    // Release only the event latch.
                    // Preserve the junction memory record.

                    irPathEventLatched = false;

                    commandHandled = true;
                }
            }
// ----------------------------------
// COMMAND 2: EXECUTION ACCEPTED
// ----------------------------------

else if (
    incomingType == SPI_CMD_EXECUTION_ACCEPTED
) {

    uint8_t executionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_EXECUTION_STATUS
        ];

    uint8_t motionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_MOTION_STATUS
        ];

    uint8_t commandFlags =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_FLAGS
        ];

    if (
        incomingJunctionId != 0 &&
        (commandFlags & 0xE7U) == 0 &&
        executionStatus == SPI_EXECUTION_ACCEPTED &&
        motionStatus == SPI_MOTION_STOPPED &&
        irActiveJunction.active &&
        incomingJunctionId ==
            irActiveJunction.junctionId &&
        irActiveJunction.lifecycle ==
            IR_JUNCTION_LIFECYCLE_DECISION_READY &&
        irActiveJunction.selectedDirection !=
            IR_JUNCTION_EXIT_NONE &&
        !irActiveJunction.turnCommandSent
    ) {

        // UNO has accepted the stored LSRB decision.
       // UNO has accepted the stored LSRB decision.

irActiveJunction.turnCommandSent = true;

// Request physical execution-start reference from UNO.

nanoJunctionExecutionStartRequest = true;

commandHandled = true;
    }
}
// ----------------------------------
// COMMAND 3: EXECUTION STARTED
// ----------------------------------

else if (
    incomingType == SPI_CMD_EXECUTION_STARTED
) {

    uint8_t executionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_EXECUTION_STATUS
        ];

    uint8_t motionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_MOTION_STATUS
        ];

    uint8_t commandFlags =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_FLAGS
        ];

    bool expectedMotion = false;

    if (
        irActiveJunction.selectedDirection ==
        IR_JUNCTION_EXIT_LEFT ||
        irActiveJunction.selectedDirection ==
        IR_JUNCTION_EXIT_RIGHT
    ) {
        expectedMotion =
            (motionStatus == SPI_MOTION_TURNING);
    }

    else if (
        irActiveJunction.selectedDirection ==
        IR_JUNCTION_EXIT_STRAIGHT
    ) {
        expectedMotion =
            (motionStatus == SPI_MOTION_FORWARD);
    }

    if (
        incomingJunctionId != 0 &&
        (commandFlags & 0xE7U) == 0 &&
        executionStatus == SPI_EXECUTION_RUNNING &&
        expectedMotion &&
        irActiveJunction.active &&
        incomingJunctionId ==
            irActiveJunction.junctionId &&
        irActiveJunction.turnCommandSent &&
        irActiveJunction.lifecycle ==
            IR_JUNCTION_LIFECYCLE_DECISION_READY &&
        !irActiveJunction.turnExecutionComplete
    ) {
        // UNO confirms actual execution has started.
        irActiveJunction.lifecycle =
    IR_JUNCTION_LIFECYCLE_EXECUTING;

// UNO has captured the physical starting yaw
// and acknowledged execution.

nanoJunctionExecutionStartRequest = false;

commandHandled = true;
    }
}
// ----------------------------------
// COMMAND 4: EXECUTION COMPLETED
// ----------------------------------

else if (
    incomingType == SPI_CMD_EXECUTION_COMPLETED
) {

    uint8_t executionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_EXECUTION_STATUS
        ];

    uint8_t motionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_MOTION_STATUS
        ];

    uint8_t commandFlags =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_FLAGS
        ];

    bool validCompletion =
        incomingJunctionId != 0 &&
       (commandFlags & 0xE7U) == 0 &&
        executionStatus == SPI_EXECUTION_COMPLETED &&
        (
    motionStatus == SPI_MOTION_STOPPED ||
    motionStatus == SPI_MOTION_FORWARD
) &&
        irActiveJunction.active &&
        incomingJunctionId ==
            irActiveJunction.junctionId &&
        irActiveJunction.lifecycle ==
            IR_JUNCTION_LIFECYCLE_EXECUTING &&
        irActiveJunction.turnCommandSent &&
        !irActiveJunction.turnExecutionComplete;

    if (validCompletion) {

        // Confirm physical execution completion.
        irActiveJunction.turnExecutionComplete = true;

        irActiveJunction.executionCompletedAtUs =
            micros();

        irActiveJunction.lifecycle =
            IR_JUNCTION_LIFECYCLE_COMPLETED;

        commandHandled = true;
    }
}
// ----------------------------------
// COMMAND 5: COMPLETION ACKNOWLEDGED
// ----------------------------------

else if (
    incomingType == SPI_CMD_COMPLETION_ACKNOWLEDGED
) {

    uint8_t executionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_EXECUTION_STATUS
        ];

    uint8_t motionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_MOTION_STATUS
        ];

    uint8_t commandFlags =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_FLAGS
        ];

    bool validAcknowledgement =
        incomingJunctionId != 0 &&
        (commandFlags & 0xE7U) == 0 &&
        executionStatus == SPI_EXECUTION_COMPLETED &&
        (
    motionStatus == SPI_MOTION_STOPPED ||
    motionStatus == SPI_MOTION_FORWARD
) &&
        irActiveJunction.active &&
        incomingJunctionId ==
            irActiveJunction.junctionId &&
        irActiveJunction.lifecycle ==
            IR_JUNCTION_LIFECYCLE_COMPLETED &&
        irActiveJunction.turnCommandSent &&
        irActiveJunction.turnExecutionComplete &&
        !irActiveJunction.completionAcknowledged;

    if (validAcknowledgement) {

        // Record successful completion acknowledgement.
        irActiveJunction.completionAcknowledged = true;

        irActiveJunction.lifecycle =
            IR_JUNCTION_LIFECYCLE_ACKNOWLEDGED;

        // ----------------------------------
        // RELEASE ACTIVE JUNCTION MEMORY
        // ----------------------------------

        irActiveJunction.active = false;
        nanoJunctionExecutionStartRequest = false;
        irActiveJunction.recoveryRequired = false;

        // ----------------------------------
        // RESET JUNCTION CLASSIFICATION
        // ----------------------------------

        irJunctionState =
            IR_JUNCTION_STATE_NONE;

        irJunctionAvailableExits =
            IR_JUNCTION_EXIT_NONE;

        irJunctionType =
            IR_JUNCTION_NONE;

        irJunctionSelectedDirection =
            IR_JUNCTION_EXIT_NONE;

        irJunctionCandidateCount = 0;
        irJunctionLineLossCount = 0;
        irJunctionStraightReacquireCount = 0;

        irJunctionCaptureMask = 0;
        irJunctionEntryMask = 0;
        irJunctionCandidateStartedUs = 0;

        // ----------------------------------
        // RESET PATH-EVENT MEMORY
        // ----------------------------------

        irPathEventLatched = false;

        irPathEvent =
            IR_PATH_EVENT_NONE;

        irPathEventCaptureMask = 0;
        irPathEventTimestampUs = 0;

        irPathCandidateStartMask = 0;
        irPathCandidateStartedUs = 0;

        irStraightRightCenteredCount = 0;
        // Command successfully processed.
        commandHandled = true;
    }
}


// ----------------------------------
// COMMAND 6: RECOVERY OWNERSHIP HANDOFF
// ----------------------------------

else if (
    incomingType == SPI_CMD_MOTION_STATUS_UPDATE
) {

    uint8_t executionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_EXECUTION_STATUS
        ];

    uint8_t motionStatus =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_MOTION_STATUS
        ];

    uint8_t commandFlags =
        spiRxCommandBuffer[
            SPI_CMD_BYTE_FLAGS
        ];

    // Recovery commands require a clear route context.

    bool routeContextClear =
        incomingJunctionId == 0 &&
        !irActiveJunction.active &&
        irJunctionState == IR_JUNCTION_STATE_NONE &&
        irJunctionCandidateCount == 0 &&
        irPathEvent == IR_PATH_EVENT_NONE &&
        !irPathEventLatched &&
        !irPathCandidateRearmRequired &&
        !irDeadEndRouteEventGuard;

    if (routeContextClear) {

        // ==================================
        // ACTION 1: TRANSFER CONTROL TO NANO
        // ==================================

        if (
            (commandFlags & 0xE7U) == SPI_RECOVERY_HANDOFF &&
            executionStatus == SPI_EXECUTION_ACCEPTED &&
            motionStatus == SPI_MOTION_RECOVERING &&
            irDeadEndRecoveryState ==
                IR_DEAD_END_CONFIRMED
        ) {

            irDeadEndReacquireCount = 0;

            irDeadEndRecoveryState =
                IR_DEAD_END_REVERSE_SEARCH;

            commandHandled = true;
        }

        // ==================================
        // ACTION 2: RELEASE RECOVERY CONTROL
        // ==================================

        else if (
            (commandFlags & 0xE7U) == SPI_RECOVERY_RELEASE &&
            executionStatus == SPI_EXECUTION_NONE &&
            motionStatus == SPI_MOTION_UNKNOWN &&
            irDeadEndRecoveryState ==
                IR_DEAD_END_COMPLETE
        ) {

            irDeadEndRecoveryState =
                IR_DEAD_END_IDLE;

            irDeadEndReacquireCount = 0;
            irDeadEndLineLossCount = 0;

            irDeadEndDetectionArmed = false;
            irDeadEndRouteEventGuard = false;

            commandHandled = true;
        }
    }
}
            // ----------------------------------
            // UPDATE ACCEPTED COMMAND SEQUENCE
            // ----------------------------------

            if (commandHandled) {

                spiLastAcceptedCommandSequence =
                    incomingSequence;

                spiHasAcceptedCommandSequence = true;
            }
        }
    }

    // --------------------------------------
    // RELEASE RECEIVE BUFFER
    // --------------------------------------

    uint8_t savedSREG = SREG;
    cli();

    spiCommandFrameReady = false;
    spiRxTransactionComplete = false;
    spiRxFrameLength = 0;
    spiRxOverflow = false;
    spiRxIndex = 0;

    SREG = savedSREG;
}
// ========================================
// FULL RESTART AFTER U-TURN
// ========================================
const uint8_t RESET_UNO_PIN  = 9;   // Nano D9 -> UNO RESET
const uint8_t RESET_SELF_PIN = 3;   // Nano D3 -> Nano RST

void restartBothBoards() {
    motorOutputsOff();
    Serial.println(F("RESTART AFTER U-TURN"));
    Serial.flush();
    delay(300);                         // robot is still; lets the IMU settle

    pinMode(RESET_UNO_PIN, OUTPUT);     // pulse the UNO's RESET low
    digitalWrite(RESET_UNO_PIN, LOW);
    delay(50);
    pinMode(RESET_UNO_PIN, INPUT);      // release; the UNO has a pull-up

    delay(20);
    pinMode(RESET_SELF_PIN, OUTPUT);    // resets this Nano immediately
    digitalWrite(RESET_SELF_PIN, LOW);
    while (true) { }
}
// ==========================================
// PREPARE COMPACT TELEMETRY FRAME
// ==========================================

void prepareIRTransmissionPacket() {

    // Select inactive transmission buffer
    uint8_t buildBuffer = spiActiveBuffer ^ 1;

    uint8_t savedSREG = SREG;
    cli();

    bool bufferBusy =
        spiSendingPacket &&
        (spiSendingBufferIndex == buildBuffer);

    SREG = savedSREG;

    if (bufferBusy) {
        return;
    }

    volatile uint8_t *packet =
        spiIrTxBuffer[buildBuffer];

    // BYTE 0: HEADER
    packet[0] = SPI_IR_PACKET_HEADER;

    // BYTE 1: PROTOCOL VERSION
    packet[1] = SPI_PROTOCOL_VERSION;

    // BYTE 2: SAMPLE SEQUENCE
    packet[2] = spiSequence;


    // BYTE 3: STATUS FLAGS

    uint8_t statusFlags = 0;

    if (irSensorDataHealthy)       statusFlags |= (1U << 0);
    if (irCalibrationValid)        statusFlags |= (1U << 1);
    if (irMeasurementValid)        statusFlags |= (1U << 2);
    if (irLinePositionValid)       statusFlags |= (1U << 3);
    if (irPositionSupportValid)    statusFlags |= (1U << 4);
    if (irPatternAmbiguous)        statusFlags |= (1U << 5);
    if (irPathEventLatched)        statusFlags |= (1U << 6);
    if (irActiveJunction.active)   statusFlags |= (1U << 7);

    packet[3] = statusFlags;


    // BYTE 4: LINE STATE
    packet[4] = (uint8_t)irLineState;


    // BYTES 5-6: SIGNED LINE POSITION (um)

    int16_t positionUm =
        irLinePositionValid ? irLinePositionUm : 0;

    uint16_t positionBits = (uint16_t)positionUm;

    packet[5] = (uint8_t)(positionBits & 0xFFU);
    packet[6] = (uint8_t)(positionBits >> 8);


    // BYTE 7: COMBINED CONFIDENCE (0-255)

    uint16_t confidence = irCombinedConfidence;

    if (confidence > 1000) {
        confidence = 1000;
    }

    packet[7] = (uint8_t)(
        ((uint32_t)confidence * 255UL + 500UL) / 1000UL
    );


    // BYTE 8: SENSOR FAULT MASK
    packet[8] = irSensorFaultMask;


    // BYTE 9: CURRENT SENSOR MASK
    packet[9] = irCurrentSensorMask;


    // BYTES 10-11: ACTIVE JUNCTION ID

    uint16_t junctionId =
        irActiveJunction.active
            ? irActiveJunction.junctionId
            : 0;

    packet[10] = (uint8_t)(junctionId & 0xFFU);
    packet[11] = (uint8_t)(junctionId >> 8);


    // BYTE 12: SOURCE + PATH EVENT + TOPOLOGY

    uint8_t source =
        irActiveJunction.active
            ? (uint8_t)irActiveJunction.source
            : IR_JUNCTION_RECORD_SOURCE_NONE;

    uint8_t pathEvent = (uint8_t)irPathEvent;

    uint8_t junctionType =
        irActiveJunction.active
            ? (uint8_t)irActiveJunction.junctionType
            : IR_JUNCTION_UNKNOWN;

    packet[12] =
        (source & 0x03U) |
        ((pathEvent & 0x07U) << 2) |
        ((junctionType & 0x07U) << 5);


    // BYTE 13: LIFECYCLE + SELECTED DIRECTION

    uint8_t lifecycle =
        irActiveJunction.active
            ? (uint8_t)irActiveJunction.lifecycle
            : IR_JUNCTION_LIFECYCLE_IDLE;

    uint8_t direction =
        irActiveJunction.active
            ? (uint8_t)irActiveJunction.selectedDirection
            : IR_JUNCTION_EXIT_NONE;

    packet[13] =
        (lifecycle & 0x0FU) |
        ((direction & 0x07U) << 4);


    // BYTE 14: EXITS + JUNCTION FLAGS

    uint8_t exits =
        irActiveJunction.active
            ? irActiveJunction.availableExits
            : IR_JUNCTION_EXIT_NONE;

    uint8_t recordFlags = exits & 0x07U;

    if (irActiveJunction.active) {

        if (irActiveJunction.recoveryRequired)
            recordFlags |= (1U << 3);

        if (irActiveJunction.turnCommandSent)
            recordFlags |= (1U << 4);

        if (irActiveJunction.turnExecutionComplete)
            recordFlags |= (1U << 5);

        if (irActiveJunction.completionAcknowledged)
            recordFlags |= (1U << 6);
    }

    packet[14] = recordFlags;


    // BYTE 15: JUNCTION STATE + DEAD-END STATE

    packet[15] =
        ((uint8_t)irJunctionState & 0x07U) |
        (((uint8_t)irDeadEndRecoveryState & 0x07U) << 3);


    // BYTE 16: RESERVED FOR FUTURE EXTENSION
    // UNO timestamps frame reception locally.
    // BYTE 16: COMMAND ACKNOWLEDGEMENT VALIDITY

packet[16] =

    (spiHasAcceptedCommandSequence
        ? NANO_A5_ACK_VALID
        : 0) |

    (nanoJunctionExecutionStartRequest
        ? NANO_A5_JUNCTION_START_REQUEST
        : 0) |

    ((motorCommandRunning && !motorBenchTestEnabled)
        ? NANO_A5_MOTOR_DRIVE_ACTIVE
        : 0) |

    ((irDeadEndRecoveryState ==
        IR_DEAD_END_LINE_REACQUIRED ||
      irDeadEndRecoveryState ==
        IR_DEAD_END_U_TURN)
        ? NANO_A5_UTURN_REFERENCE_REQUEST
        : 0) |

    ((irDeadEndRecoveryState ==
        IR_DEAD_END_LINE_REACQUIRED ||
      irDeadEndRecoveryState ==
        IR_DEAD_END_U_TURN) &&
      irDeadEndUturnTurnRight
        ? NANO_A5_RECOVERY_TURN_RIGHT
        : 0) |

    (irDeadEndRecoveryState ==
        IR_DEAD_END_COMPLETE
        ? NANO_A5_RECOVERY_COMPLETE_REQUEST
        : 0) |

    (nanoMotorControlArmed
        ? NANO_A5_MOTOR_ARMED
        : 0);
    // BYTE 17: LAST ACCEPTED UNO COMMAND SEQUENCE
    packet[17] = spiLastAcceptedCommandSequence;


    // BYTE 18: CRC-8/ATM
    packet[18] = calculateSPIcrc8(packet, 18);
    // ========================================
// LOCAL JUNCTION COMPLETION RELEASE
// ========================================

// Keep the completed junction visible in A5
// telemetry for the configured number of frames.
// No UNO acknowledgement is required.

if (
    nanoJunctionCompletionFramesRemaining > 0 &&

    irActiveJunction.active &&

    irActiveJunction.lifecycle ==
        IR_JUNCTION_LIFECYCLE_COMPLETED &&

    irActiveJunction.turnExecutionComplete
) {

    nanoJunctionCompletionFramesRemaining--;


    if (nanoJunctionCompletionFramesRemaining == 0) {

        // Release active junction memory locally.

        irActiveJunction.active = false;

        irActiveJunction.recoveryRequired = false;

        irActiveJunction.turnCommandSent = false;

        irActiveJunction.turnExecutionComplete = false;

        irActiveJunction.completionAcknowledged = false;


        // Reset junction classifier.

        irJunctionState =
            IR_JUNCTION_STATE_NONE;

        irJunctionAvailableExits =
            IR_JUNCTION_EXIT_NONE;

        irJunctionType =
            IR_JUNCTION_NONE;

        irJunctionSelectedDirection =
            IR_JUNCTION_EXIT_NONE;

        irJunctionCandidateCount = 0;

        irJunctionLineLossCount = 0;

        irJunctionStraightReacquireCount = 0;

        irJunctionCaptureMask = 0;

        irJunctionEntryMask = 0;

        irJunctionCandidateStartedUs = 0;


        // Reset path-event latch.

        irPathEventLatched = false;

        irPathEvent =
            IR_PATH_EVENT_NONE;

        irPathEventCaptureMask = 0;

        irPathEventTimestampUs = 0;

        irPathCandidateStartMask = 0;

        irPathCandidateStartedUs = 0;

        irPathCandidateRearmRequired = false;

        irPathExpiredCandidateMask = 0;

        irStraightRightCenteredCount = 0;


        // Prevent premature dead-end detection.
        // Re-arm only after stable line tracking.

        irDeadEndRouteEventGuard = true;

        irDeadEndDetectionArmed = false;

        irDeadEndLineLossCount = 0;


        // Re-establish the current sensor pattern
        // as the temporal reference.

        irPreviousSensorMask =
            irCurrentSensorMask;

        irPreviousSensorMaskValid = true;


        // Clear only the completed junction's
        // turn-progress state.
        // Preserve the local heading offset.

        nanoJunctionTurn = {};

        nanoJunctionExecutionStartRequest = false;
    }
}
// ========================================
// LOCAL DEAD-END COMPLETION RETENTION
// ========================================

// Retain COMPLETE in existing A5 telemetry
// for ten prepared frames. No UNO release
// command or acknowledgement is needed.

if (
    irDeadEndRecoveryState ==
        IR_DEAD_END_COMPLETE &&

    nanoDeadEndCompletionFramesRemaining > 0
) {

    nanoDeadEndCompletionFramesRemaining--;

    if (
        nanoDeadEndCompletionFramesRemaining == 0
    ) {
          // Restart both boards only if the line is visible again.
        if (irCurrentSensorMask != 0x00) {
            restartBothBoards();
        }
        // Return to normal navigation locally.

        irDeadEndRecoveryState =
            IR_DEAD_END_IDLE;

        irDeadEndReacquireCount = 0;

        irDeadEndLineLossCount = 0;

        nanoDeadEndTurnTargetReachedLocal = false;

        nanoDeadEndTurnProgress = {};

        nanoDeadEndStateStartedUs = 0;


        // Re-arm dead-end detection only after
        // stable normal line tracking resumes.

        irDeadEndDetectionArmed = false;

        irDeadEndRouteEventGuard = true;


        irPreviousSensorMask =
            irCurrentSensorMask;

        irPreviousSensorMaskValid = true;
    }
}
    // Increment sequence for the next new frame
    spiSequence++;


    // Publish completed frame atomically

    savedSREG = SREG;
    cli();

    spiActiveBuffer = buildBuffer;

    SREG = savedSREG;
}

// Check separation between black and white ranges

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


// Calculate calibration checksum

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


// Validate complete calibration record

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

// ==========================================
// CONFIDENCE ESTIMATION — COMPONENT 1
// CALIBRATION SEPARATION QUALITY
// ==========================================

bool calculateIRCalibrationQuality() {

    // Calibration must already be valid
    if (!irCalibrationValid ||
        !isIRCalibrationValid(irCalibration)) {

        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {
            irCalibrationQuality[i] = 0;
        }

        return false;
    }

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        // Retrieve stored calibration ranges
        uint16_t whiteMin = irCalibration.whiteMin[i];
        uint16_t whiteMax = irCalibration.whiteMax[i];

        uint16_t blackMin = irCalibration.blackMin[i];
        uint16_t blackMax = irCalibration.blackMax[i];

        uint32_t separation = 0;

        // Width of each calibration range
        uint32_t whiteSpan = whiteMax - whiteMin;
        uint32_t blackSpan = blackMax - blackMin;


        // ==================================
        // DETERMINE CALIBRATION POLARITY
        // ==================================

        if (blackMin > whiteMax) {

            // White readings are lower
            separation = blackMin - whiteMax;
        }

        else if (whiteMin > blackMax) {

            // White readings are higher
            separation = whiteMin - blackMax;
        }

        else {

            irCalibrationQuality[i] = 0;
            return false;
        }


        // ==================================
        // CALCULATE QUALITY SCORE
        // ==================================

        uint32_t denominator =
            separation + whiteSpan + blackSpan;

        if (denominator == 0) {

            irCalibrationQuality[i] = 0;
            return false;
        }

        uint32_t score =
            (separation * 100UL) / denominator;

        // Limit score to 0–100
        if (score > 100) {
            score = 100;
        }

        irCalibrationQuality[i] = (uint8_t)score;
    }

    return true;
}
// ==========================================
// IR CALIBRATION QUALITY DIAGNOSTICS
// ==========================================

void printIRCalibrationQuality() {

    if (!irCalibrationValid) {

        Serial.println(F("IR CALIBRATION QUALITY: INVALID"));
        return;
    }

    Serial.println();
    Serial.println(F("===== IR SENSOR QUALITY ====="));

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        Serial.print(F("IR"));
        Serial.print(i + 1);

        Serial.print(F(" Quality: "));

        Serial.print(irCalibrationQuality[i]);

        Serial.println(F("/100"));
    }

    Serial.println(F("============================="));
}
// ==========================================
// MAJOR 2 — STEP 2.2B
// SURFACE RANGE CAPTURE
// ==========================================

void captureIRSurface(
    uint16_t destinationMin[IR_SENSOR_COUNT],
    uint16_t destinationMax[IR_SENSOR_COUNT],
    const __FlashStringHelper *surfaceName
) {

    // Initialize minimum and maximum values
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
// ==========================================
// EEPROM CALIBRATION STORAGE
// ==========================================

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
        Serial.println(F("CALIBRATION REJECTED."));

        Serial.println(
            F("Repeat W or B with better surface coverage.")
        );

        return false;
    }

    // Prepare calibration record
    irCalibration.magic = IR_EEPROM_MAGIC;
    irCalibration.version = IR_EEPROM_VERSION;

    irCalibration.checksum =
        calculateIRChecksum(irCalibration);

    // Write calibration to EEPROM
    EEPROM.put(IR_EEPROM_ADDRESS, irCalibration);

    // Read back and verify
    IRCalibrationRecord verification;

    EEPROM.get(IR_EEPROM_ADDRESS, verification);

    if (isIRCalibrationValid(verification)) {

        irCalibration = verification;

        irCalibrationValid = true;
        irCalibrationMode = false;
        calculateIRCalibrationQuality();
        printIRCalibrationQuality();
        Serial.println();
        Serial.println(
            F("IR CALIBRATION SAVED SUCCESSFULLY.")
        );

        return true;
    }

    Serial.println(F("EEPROM VERIFICATION FAILED."));

    irCalibrationValid = false;

    return false;
}
// ==========================================
// MAJOR 2 — STEP 2.2C
// LOAD CALIBRATION FROM EEPROM
// ==========================================

void loadIRCalibrationFromEEPROM() {

    EEPROM.get(IR_EEPROM_ADDRESS, irCalibration);

    if (isIRCalibrationValid(irCalibration)) {

        irCalibrationValid = true;
        calculateIRCalibrationQuality();
        printIRCalibrationQuality();
        Serial.println(
            F("Valid IR calibration loaded from EEPROM.")
        );
    }

    else {

        irCalibrationValid = false;

        Serial.println(
            F("No valid IR calibration found.")
        );
        calculateIRCalibrationQuality();
        Serial.println(
            F("Send C to start calibration.")
        );
    }
}
// ==========================================
// MAJOR 2 — STEP 2.2D
// SERIAL CALIBRATION CONTROLLER
// ==========================================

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
// ========================================
// TEMPORARY MOTOR BENCH TEST COMMANDS
// ========================================


// ENTER MOTOR TEST MODE

if (command == 'T') {

    stopMotorBenchPulse();

    motorBenchTestEnabled = true;
nanoMotorControlArmed = false;

motorRequireFreshStopBeforeRun = true;
    motorCommandRunning = false;



    Serial.println();

    Serial.println(
        F("MOTOR BENCH TEST MODE ENABLED")
    );

    Serial.println(
        F("1=LEFT+ 2=RIGHT+ 3=BOTH+")
    );

    Serial.println(
        F("4=LEFT- 5=RIGHT- 0=STOP")
    );

    Serial.println(
        F("Q=EXIT TEST MODE")
    );

    continue;
}


// EXIT MOTOR TEST MODE

if (command == 'Q') {

    stopMotorBenchPulse();

    motorBenchTestEnabled = false;
nanoMotorControlArmed = false;

motorRequireFreshStopBeforeRun = false;
    motorCommandRunning = false;

    Serial.println(
        F("MOTOR BENCH TEST MODE DISABLED")
    );

    continue;
}


// IMMEDIATE STOP

if (command == '0') {

    stopMotorBenchPulse();

    Serial.println(
        F("MANUAL STOP: STBY LOW")
    );

    continue;
}


// ALL OTHER MOTOR TEST COMMANDS

if (
    command >= '1' &&
    command <= '5'
) {

    if (!motorBenchTestEnabled) {

        Serial.println(
            F("SEND T TO ENTER MOTOR TEST MODE")
        );

        continue;
    }


    switch (command) {

        // LEFT MOTOR — POSITIVE ELECTRICAL DIRECTION

        case '1':

            startMotorBenchPulse(
                MOTOR_BENCH_TEST_PWM,
                0
            );

            Serial.println(
                F("TEST LEFT MOTOR A: POSITIVE")
            );

            break;


        // RIGHT MOTOR — POSITIVE ELECTRICAL DIRECTION

        case '2':

            startMotorBenchPulse(
                0,
                MOTOR_BENCH_TEST_PWM
            );

            Serial.println(
                F("TEST RIGHT MOTOR B: POSITIVE")
            );

            break;


        // BOTH MOTORS — POSITIVE ELECTRICAL DIRECTION

        case '3':

            startMotorBenchPulse(
                MOTOR_BENCH_TEST_PWM,
                MOTOR_BENCH_TEST_PWM
            );

            Serial.println(
                F("TEST BOTH MOTORS: POSITIVE")
            );

            break;


        // LEFT MOTOR — REVERSE ELECTRICAL DIRECTION

        case '4':

            startMotorBenchPulse(
                -MOTOR_BENCH_TEST_PWM,
                0
            );

            Serial.println(
                F("TEST LEFT MOTOR A: REVERSE")
            );

            break;


        // RIGHT MOTOR — REVERSE ELECTRICAL DIRECTION

        case '5':

            startMotorBenchPulse(
                0,
                -MOTOR_BENCH_TEST_PWM
            );

            Serial.println(
                F("TEST RIGHT MOTOR B: REVERSE")
            );

            break;
    }

    continue;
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

                Serial.println(F("Send C first."));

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

                Serial.println(F("Send C first."));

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

// ========================================
// SPI SLAVE TRANSFER INTERRUPT
// REQUEST-BYTE PROTOCOL
// (kept as short as possible so it can keep up
//  with the Uno master at 1 MHz, no gaps)
// ========================================
// ========================================
// SPI SLAVE TRANSFER INTERRUPT
// TRANSMIT LIVE IR DATA
// ========================================

// ========================================
// STAGE 3 — SPI SLAVE TRANSFER INTERRUPT
// SUPPORTS BOTH SPI PROTOCOLS
// ========================================

ISR(SPI_STC_vect) {

#if SPI_DEBUG
    spiIsrCount++;
#endif

    uint8_t receivedByte = SPDR;

// ====================================
// 1. A6 MOTOR / MOTION TRANSACTION
// ====================================

if (spiMotorTransactionSelected) {

    if (spiReceivingMotorPacket) {

        uint8_t rxIndex = spiMotorRxIndex;

        // First byte identifies the packet format.

        // ====================================
// ====================================
// DETECT D6 MOTOR OR D7 V3 FRAME
// ====================================
// ====================================
// DETECT A6 VERSION 3 ESTIMATOR FRAME
// ====================================

if (rxIndex == 0) {

    if (
        receivedByte ==
        NANO_MOTION_HEADER_V3
    ) {

        // Received D7 header.
        // Wait for the version byte.

        spiMotorExpectedPacketSize = 2;
    }

    else {

        spiMotorRxOverflow = true;
    }
}

else if (
    rxIndex == 1 &&

    spiMotorRxBuffer[0] ==
        NANO_MOTION_HEADER_V3
) {

    if (
        receivedByte ==
        NANO_MOTION_VERSION_V3
    ) {

        spiMotorExpectedPacketSize =
            NANO_MOTION_PACKET_SIZE_V3;
    }

    else {

        spiMotorRxOverflow = true;
    }
}
        // Receive according to detected packet size.

        if (
            !spiMotorRxOverflow &&
            spiMotorExpectedPacketSize > 0 &&
            rxIndex < spiMotorExpectedPacketSize
        ) {

            spiMotorRxBuffer[rxIndex] = receivedByte;
        }

        else {

            spiMotorRxOverflow = true;
        }

        spiMotorRxIndex = rxIndex + 1;
    }

    // Receive-only transaction.
    SPDR = 0x00;
}
   
    // ====================================
    // 2. EXISTING TELEMETRY TRANSACTION
    // ====================================

    else if (spiSendingPacket) {

        // Capture existing UNO lifecycle command.

        if (spiRxAccepting) {

            uint8_t rxIndex = spiRxIndex;

            if (rxIndex < SPI_COMMAND_FRAME_SIZE) {

                spiRxCommandBuffer[rxIndex] = receivedByte;

                rxIndex++;

                spiRxIndex = rxIndex;


                if (rxIndex == SPI_COMMAND_FRAME_SIZE) {

                    spiRxFrameLength = rxIndex;

                    spiCommandFrameReady = true;

                    spiRxAccepting = false;
                }
            }

            else {

                spiRxOverflow = true;

                spiRxAccepting = false;
            }
        }


        // Continue transmitting existing IR telemetry.

        uint8_t txIndex = spiTxIndex;

        if (txIndex < SPI_IR_PACKET_SIZE) {

            uint8_t buffer = spiSendingBufferIndex;

            SPDR = spiIrTxBuffer[buffer][txIndex];

            spiTxIndex = txIndex + 1;
        }

        else {

            spiSendingPacket = false;

            spiTxIndex = 0;

            spiTxFrameComplete = true;

            SPDR = 0x00;
        }
    }


    // ====================================
    // 3. WAIT FOR A NEW REQUEST BYTE
    // ====================================

    else {

        // --------------------------------
        // REQUEST A: EXISTING TELEMETRY
        // --------------------------------

        if (receivedByte == SPI_REQUEST_BYTE) {

            uint8_t buffer = spiActiveBuffer;

            spiSendingBufferIndex = buffer;

            SPDR = spiIrTxBuffer[buffer][0];

            spiTxIndex = 1;

            spiSendingPacket = true;
        }


        // --------------------------------
        // REQUEST B: MOTOR COMMAND
        // --------------------------------

        else if (
            receivedByte == SPI_MOTOR_REQUEST_BYTE
        ) {

            spiMotorTransactionSelected = true;

            // Prevent this transaction from being
            // interpreted as a lifecycle command.

            spiRxAccepting = false;

if ( !spiMotionStateFrameReady
) {

    spiReceivingMotorPacket = true;

    spiMotorRxIndex = 0;

    spiMotorExpectedPacketSize = 0;

    spiMotorRxOverflow = false;
}
else {

                // Previous motor frame has not yet
                // been processed. Reject this frame.

                spiReceivingMotorPacket = false;
            }


            SPDR = 0x00;
        }


        // --------------------------------
        // UNKNOWN REQUEST
        // --------------------------------

        else {

            SPDR = 0x00;
        }
    }
}


// ========================================
// CHIP SELECT (SS = D10 = PB2) PIN-CHANGE INTERRUPT
// - Resets the protocol state at the start and end of
//   every transaction.
// - Pauses the Timer0 overflow interrupt (millis/micros)
//   while SS is LOW, so it cannot delay the SPI ISR.
//   The overflow flag stays latched, so no time is lost.
// ========================================

// ========================================
// STAGE 3 — CHIP SELECT STATE MANAGEMENT
// ========================================

ISR(PCINT0_vect) {

    // ====================================
    // SS HIGH — TRANSACTION COMPLETED
    // ====================================

    if (PINB & _BV(PINB2)) {


        // =================================
        // MOTOR COMMAND TRANSACTION
        // =================================

        if (spiMotorTransactionSelected) {
if (
    spiReceivingMotorPacket &&
    !spiMotorRxOverflow &&
    !spiMotionStateFrameReady
) {

    if (
        spiMotorExpectedPacketSize ==
            NANO_MOTION_PACKET_SIZE_V3 &&

        spiMotorRxIndex ==
            NANO_MOTION_PACKET_SIZE_V3
    ) {

        spiMotionStateFrameReady = true;
    }
} 


            spiMotorTransactionSelected = false;

            spiReceivingMotorPacket = false;

            spiMotorRxIndex = 0;

            spiMotorRxOverflow = false;
            spiMotorExpectedPacketSize = 0;

            // Reset only temporary transfer state.
            // Do not disturb the lifecycle receive buffer.

            spiSendingPacket = false;

            spiTxIndex = 0;

            spiTxFrameComplete = false;

            spiRxAccepting = false;

            spiRxIndex = 0;
        }


        // =================================
        // EXISTING TELEMETRY TRANSACTION
        // =================================

        else {

            if (
                spiCommandFrameReady &&
                spiRxFrameLength == SPI_COMMAND_FRAME_SIZE &&
                !spiRxOverflow &&
                spiTxFrameComplete
            ) {

                spiRxTransactionComplete = true;
            }

            else if (!spiRxTransactionComplete) {

                spiCommandFrameReady = false;

                spiRxTransactionComplete = false;

                spiRxFrameLength = 0;

                spiRxIndex = 0;

                spiRxOverflow = false;
            }


            spiSendingPacket = false;

            spiTxIndex = 0;

            spiTxFrameComplete = false;

            spiRxAccepting = false;

            spiRxIndex = 0;
        }
    }


    // ====================================
    // SS LOW — NEW TRANSACTION
    // ====================================

    else {

        spiSendingPacket = false;

        spiTxIndex = 0;

        spiTxFrameComplete = false;


        // Reset motor transaction staging.
        // Do not erase a completed pending frame.

        spiMotorTransactionSelected = false;

        spiReceivingMotorPacket = false;
        spiMotorExpectedPacketSize = 0;
        spiMotorRxIndex = 0;

        spiMotorRxOverflow = false;


        spiRxIndex = 0;


        if (!spiCommandFrameReady) {

            spiRxFrameLength = 0;

            spiRxOverflow = false;

            spiRxAccepting = true;

            spiRxTransactionComplete = false;
        }

        else {

            // Protect pending lifecycle command.

            spiRxAccepting = false;
        }


        SPDR = 0x00;
    }
}

// ========================================
// MOTOR NUMERIC VALIDATION
// ========================================

static bool motorIsFiniteFloat(float value) {

    return (
        value == value &&
        value <= FLT_MAX &&
        value >= -FLT_MAX
    );
}
// ========================================
// L298N — MOTOR OUTPUTS OFF
// ========================================

static void motorOutputsOff() {

    // Disable both bridges first.

    analogWrite(L298_ENA, 0);
    analogWrite(L298_ENB, 0);


    // Clear direction inputs.

    digitalWrite(L298_IN1, LOW);
    digitalWrite(L298_IN2, LOW);

    digitalWrite(L298_IN3, LOW);
    digitalWrite(L298_IN4, LOW);
}


// ========================================
// L298N — MOTOR DRIVER STOP
// ========================================

void motorDriverStop() {

    // Software disable.

    motorDriverEnabled = false;
    nanoLocalMotorOutputActive = false;
    // ENA and ENB LOW disable both bridges.

    motorOutputsOff();
}


// ========================================
// L298N — MOTOR DRIVER ENABLE
// ========================================

void motorDriverSetEnabled(bool enabled) {

    if (!enabled) {

        motorDriverStop();

        return;
    }

    // Initialise both channels at zero output.

    motorOutputsOff();

    // Permit subsequent motor commands.

    motorDriverEnabled = true;
}


// ========================================
// MAJOR 4.1 — INITIALIZE L298N
// ========================================

void initializeMotorDriver() {

    // Speed enable pins.

    pinMode(L298_ENA, OUTPUT);
    pinMode(L298_ENB, OUTPUT);


    // Left direction pins.

    pinMode(L298_IN1, OUTPUT);
    pinMode(L298_IN2, OUTPUT);


    // Right direction pins.

    pinMode(L298_IN3, OUTPUT);
    pinMode(L298_IN4, OUTPUT);


    // Begin in disabled state.

    motorDriverEnabled = false;

    motorOutputsOff();
}
// ========================================
// MAJOR 4.2 — MOTOR PWM CALIBRATION
// ========================================

int16_t calibrateMotorPWM(
    int16_t command,
    uint8_t startPWM,
    uint8_t trim
) {

    int32_t value = command;

    // Limit requested command.

    if (value > 255) value = 255;

    if (value < -255) value = -255;


    if (value == 0 || trim == 0) {

        return 0;
    }


    bool reverse = (value < 0);


    uint16_t magnitude =

        (uint16_t)(
            reverse ? -value : value
        );


    if (startPWM > MOTOR_PWM_MAX) {

        startPWM = MOTOR_PWM_MAX;
    }


    // Limit trim to 150%.

    if (trim > 150) {

        trim = 150;
    }


    // Apply relative motor compensation.

    uint16_t effort =

        (uint16_t)(
            ((uint32_t)magnitude * trim + 50UL) / 100UL
        );


    if (effort > 255) {

        effort = 255;
    }


    // Map effort into usable PWM range.

    uint16_t pwm =

        startPWM +

        (uint16_t)(
            (
                (uint32_t)effort *
                (MOTOR_PWM_MAX - startPWM)
                + 127UL
            ) / 255UL
        );


    if (pwm > MOTOR_PWM_MAX) {

        pwm = MOTOR_PWM_MAX;
    }


    return reverse ? -(int16_t)pwm : (int16_t)pwm;
}
// ========================================
// MAJOR 4.1 — SIGNED MOTOR OUTPUT
// ========================================

// ========================================
// MAJOR 4.1 — L298N SIGNED MOTOR OUTPUT
// ========================================

void setL298NMotor(
    uint8_t in1,
    uint8_t in2,
    uint8_t enablePin,
    int16_t command
) {

    // Limit command.

    if (command > 255) {

        command = 255;
    }

    else if (command < -255) {

        command = -255;
    }


    // Always disable PWM before changing direction.

    analogWrite(enablePin, 0);


    // Reject output when driver is disabled.

    if (!motorDriverEnabled) {

        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);

        return;
    }


    if (command > 0) {

        digitalWrite(in1, HIGH);
        digitalWrite(in2, LOW);

    }

    else if (command < 0) {

        digitalWrite(in1, LOW);
        digitalWrite(in2, HIGH);

        command = -command;

    }

    else {

        digitalWrite(in1, LOW);
        digitalWrite(in2, LOW);

        return;
    }


    // Apply PWM through the L298N enable input.

    analogWrite(
        enablePin,
        (uint8_t)command
    );
}
// ========================================
// LEFT AND RIGHT MOTOR CONTROL
// ========================================
// ========================================
// LEFT AND RIGHT MOTOR CONTROL
// ========================================

void setLeftMotorPWM(int16_t command) {

    command = calibrateMotorPWM(
        command,
        LEFT_MOTOR_START_PWM,
        LEFT_MOTOR_TRIM
    );


    setL298NMotor(
        L298_IN1,
        L298_IN2,
        L298_ENA,
        command
    );
}


void setRightMotorPWM(int16_t command) {

    command = calibrateMotorPWM(
        command,
        RIGHT_MOTOR_START_PWM,
        RIGHT_MOTOR_TRIM
    );


    setL298NMotor(
        L298_IN3,
        L298_IN4,
        L298_ENB,
        command
    );
}

// ========================================
// TEMPORARY MOTOR BENCH TEST
// ========================================


// Start a short motor-test pulse.
static void startMotorBenchPulse(
    int16_t leftCommand,
    int16_t rightCommand
) {

    if (!motorBenchTestEnabled) {
        return;
    }


    // Disable previous output.

    motorDriverStop();


    // Enable L298N with both PWM outputs at zero.

    motorDriverSetEnabled(true);


    // Apply left and right commands.

    setLeftMotorPWM(leftCommand);

    setRightMotorPWM(rightCommand);


    motorBenchPulseStartMs = millis();

    motorBenchPulseActive = true;
}


// Immediate stop.

static void stopMotorBenchPulse() {

    motorBenchPulseActive = false;

    motorDriverStop();
}


// Automatically stop after the test interval.

static void updateMotorBenchPulse() {

    if (!motorBenchPulseActive) {
        return;
    }


    if (
        (uint32_t)(
            millis() - motorBenchPulseStartMs
        ) >= MOTOR_BENCH_TEST_PULSE_MS
    ) {

        stopMotorBenchPulse();

        Serial.println(
F("TEST COMPLETE: MOTOR STOPPED, ENA/ENB LOW")
        );
    }
}
// ========================================
// MAJOR 4.3 — DIFFERENTIAL DRIVE COMMAND
// ========================================

bool setDifferentialDriveCommand(
    float forwardVelocityMps,
    float yawRateRadps
) {

    // ====================================
    // 1. VALIDATE REQUESTED ROBOT MOTION
    // ====================================

    if (
        !motorIsFiniteFloat(forwardVelocityMps) ||
        !motorIsFiniteFloat(yawRateRadps) ||
        !motorIsFiniteFloat(wheelTrackWidthM) ||
        !motorIsFiniteFloat(wheelRadiusM) ||
        wheelTrackWidthM <= 0.0f ||
        wheelRadiusM <= 0.0f
    ) {

        motorDriverStop();

        return false;
    }


if (!motorDriverEnabled) {

    return false;
}


    // ====================================
    // 2. DIFFERENTIAL DRIVE CONVERSION
    // ====================================

    float halfTrack = wheelTrackWidthM * 0.5f;


    float leftVelocity =

        forwardVelocityMps -
        halfTrack * yawRateRadps;


    float rightVelocity =

        forwardVelocityMps +
        halfTrack * yawRateRadps;


    // ====================================
    // 3. WHEEL ANGULAR VELOCITY
    // ====================================

    float leftWheelOmega =

        leftVelocity / wheelRadiusM;


    float rightWheelOmega =

        rightVelocity / wheelRadiusM;


    if (
        !motorIsFiniteFloat(leftWheelOmega) ||
        !motorIsFiniteFloat(rightWheelOmega)
    ) {

        motorDriverStop();

        return false;
    }


    // ====================================
    // 4. CURVATURE-PRESERVING SATURATION
    // ====================================

    float maxWheelOmega =

        fabsf(leftWheelOmega);


    if (fabsf(rightWheelOmega) > maxWheelOmega) {

        maxWheelOmega = fabsf(rightWheelOmega);
    }


    if (
        maxWheelOmega >
        MOTOR_COMMAND_MAX_WHEEL_RADPS
    ) {

        float scale =

            MOTOR_COMMAND_MAX_WHEEL_RADPS /
            maxWheelOmega;


        leftWheelOmega *= scale;

        rightWheelOmega *= scale;
    }


    // ====================================
    // 5. WHEEL SPEED TO PWM
    // ====================================

    float pwmScale =

        (float)MOTOR_COMMAND_PWM_LIMIT /
        MOTOR_COMMAND_MAX_WHEEL_RADPS;


    float leftPWM =

        leftWheelOmega * pwmScale;


    float rightPWM =

        rightWheelOmega * pwmScale;


    // Round to nearest integer.

    int16_t leftCommand =

        (int16_t)(
            leftPWM >= 0.0f ?
            leftPWM + 0.5f :
            leftPWM - 0.5f
        );


    int16_t rightCommand =

        (int16_t)(
            rightPWM >= 0.0f ?
            rightPWM + 0.5f :
            rightPWM - 0.5f
        );


    // ====================================
    // 6. MOTOR MOUNTING POLARITY
    // ====================================

    leftCommand *= LEFT_MOTOR_POLARITY;

    rightCommand *= RIGHT_MOTOR_POLARITY;


    // ====================================
    // 7. APPLY MOTOR COMMANDS
    // ====================================

    setLeftMotorPWM(leftCommand);

    setRightMotorPWM(rightCommand);


    return true;
}

// ========================================
// STEP 3 — PROCESS UNO MOTION STATE V2
// ========================================
// ========================================
// PROCESS UNO MOTION STATE V2 / V3
// ========================================

// ========================================
// PROCESS UNO MOTION STATE V3
// 30-BYTE ESTIMATOR-ONLY FRAME
// ========================================

void processReceivedMotionStateFrame() {

    if (!spiMotionStateFrameReady) {
        return;
    }

    uint8_t frame[NANO_MOTION_PACKET_SIZE_V3] = {};

    // Copy the completed SPI frame atomically.
    uint8_t savedSREG = SREG;
    cli();

    if (!spiMotionStateFrameReady) {
        SREG = savedSREG;
        return;
    }

    for (
        uint8_t i = 0;
        i < NANO_MOTION_PACKET_SIZE_V3;
        i++
    ) {
        frame[i] = spiMotorRxBuffer[i];
    }

    spiMotionStateFrameReady = false;

    SREG = savedSREG;


    // ====================================
    // 1. HEADER AND VERSION VALIDATION
    // ====================================

    if (
        frame[NANO_MOTION_V3_BYTE_HEADER] !=
            NANO_MOTION_HEADER_V3 ||

        frame[NANO_MOTION_V3_BYTE_VERSION] !=
            NANO_MOTION_VERSION_V3
    ) {
        return;
    }


    // ====================================
    // 2. CRC VALIDATION
    // ====================================

    uint8_t calculatedCRC =
        calculateSPIcrc8(
            frame,
            NANO_MOTION_CRC_INDEX_V3
        );

    if (
        calculatedCRC !=
        frame[NANO_MOTION_V3_BYTE_CRC]
    ) {
        return;
    }


    // ====================================
    // 3. READ FLAGS
    // ====================================

    uint8_t incomingSequence =
        frame[NANO_MOTION_V3_BYTE_SEQUENCE];

    uint8_t estimatorFlags =
        frame[NANO_MOTION_V3_BYTE_ESTIMATOR_FLAGS];

    uint8_t velocityFlags =
        frame[NANO_MOTION_V3_BYTE_VELOCITY_FLAGS];


    // Bits 1–5 of estimator flags are reserved.

    if ((estimatorFlags & 0x3EU) != 0) {
        return;
    }

    // Bits 4–7 of velocity flags are reserved.

    if ((velocityFlags & 0xF0U) != 0) {
        return;
    }


    // Wheel velocities cannot be valid
    // without verified forward velocity.

    if (
        (velocityFlags &
         NANO_MOTION_V3_WHEEL_VELOCITY_VALID) &&

        !(estimatorFlags &
          NANO_MOTION_V3_VERIFIED_VELOCITY_VALID)
    ) {
        return;
    }


    // Estimator agreement requires both
    // INS and EKF estimates to be valid.

    if (
        (velocityFlags &
         NANO_MOTION_V3_ESTIMATORS_AGREE) &&

        (velocityFlags & 0x0CU) != 0x0CU
    ) {
        return;
    }


    // ====================================
    // 4. SEQUENCE VALIDATION
    // ====================================

    if (unoMotionSequenceInitialized) {

        uint8_t difference =
            incomingSequence -
            unoMotionLastSequence;

        if (
            difference == 0 ||
            difference >= 128
        ) {
            return;
        }
    }


    // ====================================
    // 5. DECODE SIX FLOAT VALUES
    // ====================================

    float lateralError;
    float headingError;
    float correctedYawRate;

    float verifiedVelocity;

    float leftWheelAngularVelocity;
    float rightWheelAngularVelocity;


    memcpy(
        &lateralError,
        &frame[NANO_MOTION_V3_BYTE_EY],
        sizeof(float)
    );

    memcpy(
        &headingError,
        &frame[NANO_MOTION_V3_BYTE_EPSI],
        sizeof(float)
    );

    memcpy(
        &correctedYawRate,
        &frame[NANO_MOTION_V3_BYTE_YAW_RATE],
        sizeof(float)
    );

    memcpy(
        &verifiedVelocity,
        &frame[NANO_MOTION_V3_BYTE_VERIFIED_VELOCITY],
        sizeof(float)
    );

    memcpy(
        &leftWheelAngularVelocity,
        &frame[NANO_MOTION_V3_BYTE_LEFT_WHEEL_RADPS],
        sizeof(float)
    );

    memcpy(
        &rightWheelAngularVelocity,
        &frame[NANO_MOTION_V3_BYTE_RIGHT_WHEEL_RADPS],
        sizeof(float)
    );


    // ====================================
    // 6. NUMERICAL VALIDATION
    // ====================================

    if (
        !motorIsFiniteFloat(lateralError) ||
        !motorIsFiniteFloat(headingError) ||
        !motorIsFiniteFloat(correctedYawRate) ||
        !motorIsFiniteFloat(verifiedVelocity) ||
        !motorIsFiniteFloat(leftWheelAngularVelocity) ||
        !motorIsFiniteFloat(rightWheelAngularVelocity)
    ) {
        return;
    }


    // ====================================
    // 7. ACCEPT V3 ESTIMATOR DATA
    // ====================================

    unoMotionState.sequence =
        incomingSequence;

    unoMotionState.estimatorFlags =
        estimatorFlags;

    unoMotionState.velocityFlags =
        velocityFlags;

    unoMotionState.lateralErrorM =
        lateralError;

    unoMotionState.headingErrorRad =
        headingError;

    unoMotionState.correctedYawRateRadps =
        correctedYawRate;

    unoMotionState.verifiedForwardVelocityMps =
        verifiedVelocity;

    unoMotionState.leftWheelAngularVelocityRadps =
        leftWheelAngularVelocity;

    unoMotionState.rightWheelAngularVelocityRadps =
        rightWheelAngularVelocity;

    unoMotionState.receivedAtUs = micros();

    unoMotionState.packetValid = true;

    unoMotionLastSequence =
        incomingSequence;

    unoMotionSequenceInitialized = true;
}
// ========================================
// UNO MOTION STATE FRESHNESS CHECK
// ========================================

void updateUnoMotionStateWatchdog() {

    if (!unoMotionState.packetValid) {
        return;
    }

    uint32_t nowUs = micros();

    if (
        (uint32_t)(
            nowUs - unoMotionState.receivedAtUs
        ) >= UNO_MOTION_TIMEOUT_US
    ) {

        unoMotionState.packetValid = false;
        unoMotionSequenceInitialized = false;
    }
}
// ========================================
// STAGE 3 — MOTOR COMMAND WATCHDOG
// ========================================
// ========================================
// STAGE 4 — MOTOR COMMAND WATCHDOG
// WITH SEQUENCE RESYNCHRONIZATION
// ========================================

// ========================================
// MAJOR 4 — NANO LOCAL MOTOR ARMING
// ========================================

bool nanoMotorArmConditionsMet() {
    if (motorRequireFreshStopBeforeRun) {
    return false;
}


    // 3. Do not arm during manual bench testing

    if (
        motorBenchTestEnabled ||
        motorBenchPulseActive
    ) {
        return false;
    }


    // 4. Sensor and calibration health

    if (
        !irSensorDataHealthy ||
        !irCalibrationValid ||
        !irMeasurementValid ||
        !irLinePositionValid ||
        !irPositionSupportValid
    ) {
        return false;
    }


    // 5. Reject ambiguous and path-event conditions

    if (
        irPatternAmbiguous ||
        irPathEventLatched ||
        irActiveJunction.active
    ) {
        return false;
    }


    // 6. Reject sensor faults

    if (irSensorFaultMask != 0) {
        return false;
    }


    // 7. Require reliable line measurement

    if (
        (uint8_t)irLineState < 5 ||
        (uint8_t)irLineState > 7 ||
        irCombinedConfidence < 124U
    ) {
        return false;
    }


    // 8. No dead-end recovery during initial arming

    if (
        irDeadEndRecoveryState !=
        IR_DEAD_END_IDLE
    ) {
        return false;
    }


    return true;
}


// ========================================
// AUTOMATIC NANO MOTOR ARMING
// ========================================

void updateNanoAutomaticMotorArming() {

    // Preserve the original latched arming behaviour.

    if (nanoMotorControlArmed) {
        return;
    }

    if (nanoMotorArmConditionsMet()) {

        nanoMotorControlArmed = true;
    }
}
// ========================================
// MAJOR 4 — NANO LINE TRACKING CONTROLLER
// ========================================

// ==========================================================
// NANO-LOCAL LINE-FOLLOWING PID CONTROLLER
// ==========================================================
const int16_t PID_DEADBAND_ENTER_UM = 500;
const int16_t PID_DEADBAND_EXIT_UM  = 250;

// Gains tuned for smooth 100 Hz line tracking without hunting.
const float PID_KP_BASE =   60.0f;
const float PID_KI_BASE =    2.0f;
const float PID_KD_BASE =    3.5f;
const float PID_KFF     =    1.0f;
const float PID_KRATE   =    0.25f;

const float PID_YAW_LIMIT_RADPS    = 2.0f;
const float PID_INTEGRAL_LIMIT_M_S = 0.03f;
const float PID_MIN_CONFIDENCE     = 0.30f;

// PID not called for this long (junction turn, dead-end, stop)
// -> forget old state when it is called again.
const uint32_t PID_STALE_US = 50000UL;

struct PIDLineFollowState {
    float    integral;
    float    lastYawCmd;
    float    prevErrorM;
    float    filteredDerivMps;
    uint32_t lastUpdateUs;
    uint8_t  deadbandOut;
};
static PIDLineFollowState pidLineFollow = {};

struct PIDLineFollowDiagnostics {
    float lastErrorUm;
    float lastErrorRateUmps;
    float lastKp;
    float lastKi;
    float lastYawCmd;
    bool  lastGated;
};
static PIDLineFollowDiagnostics pidLineFollowDiag = {};

float computeLineFollowYawRate(uint32_t nowUs) {

    // Fresh start after any period where another controller
    // (junction turn / dead-end / stop) owned the motors.
    if (pidLineFollow.lastUpdateUs != 0 &&
        (uint32_t)(nowUs - pidLineFollow.lastUpdateUs) > PID_STALE_US) {
        pidLineFollow.integral         = 0.0f;
        pidLineFollow.lastYawCmd       = 0.0f;
        pidLineFollow.prevErrorM       = 0.0f;
        pidLineFollow.filteredDerivMps = 0.0f;
        pidLineFollow.deadbandOut      = 0;
        pidLineFollow.lastUpdateUs     = 0;
    }

    bool gateOpen =
        irMeasurementValid &&
        irLinePositionValid &&
        irPositionSupportValid &&
        !irPatternAmbiguous &&
        (irActiveColumnCount >= IR_MIN_ACTIVE_COLUMNS) &&
        irSensorDataHealthy &&
        irCalibrationValid;

    if (motorBenchTestEnabled || motorBenchPulseActive || !nanoMotorControlArmed) {
        gateOpen = false;
    }

    if (!gateOpen) {
        pidLineFollow.lastYawCmd *= 0.85f;
        if (fabsf(pidLineFollow.lastYawCmd) < 0.01f) {
            pidLineFollow.lastYawCmd = 0.0f;
        }
        pidLineFollow.integral         = 0.0f;   // no wind-up while gated
        pidLineFollow.prevErrorM       = 0.0f;
        pidLineFollow.filteredDerivMps = 0.0f;
        pidLineFollow.lastUpdateUs     = 0;
        pidLineFollowDiag.lastGated  = true;
        pidLineFollowDiag.lastYawCmd = pidLineFollow.lastYawCmd;
        return pidLineFollow.lastYawCmd;
    }
    pidLineFollowDiag.lastGated = false;

    int16_t posUm = irLinePositionUm;
    int16_t mag   = (posUm >= 0) ? posUm : (int16_t)(-posUm);

    if (pidLineFollow.deadbandOut == 0) {
        if (mag > PID_DEADBAND_ENTER_UM) pidLineFollow.deadbandOut = 1;
    } else {
        if (mag < PID_DEADBAND_EXIT_UM)  pidLineFollow.deadbandOut = 0;
    }
    if (pidLineFollow.deadbandOut == 0) posUm = 0;

    float errorM       = (float)posUm * 1e-6f;
    float errorRateMps = irPositionTrendUmPerSecond * 1e-6f;

    float dt;
    bool firstSample = (pidLineFollow.lastUpdateUs == 0);
    if (firstSample) {
        dt = (float)IR_SAMPLE_PERIOD_US * 1e-6f;
    } else {
        dt = (float)(nowUs - pidLineFollow.lastUpdateUs) * 1e-6f;
    }
    if (dt <= 0.0f || dt > 0.1f) {
        dt = (float)IR_SAMPLE_PERIOD_US * 1e-6f;
    }
    pidLineFollow.lastUpdateUs = nowUs;

    float rawDerivMps = firstSample ? 0.0f : (errorM - pidLineFollow.prevErrorM) / dt;
    pidLineFollow.prevErrorM = errorM;
    pidLineFollow.filteredDerivMps =
        0.65f * pidLineFollow.filteredDerivMps + 0.35f * rawDerivMps;

    float conf = (float)irCombinedConfidence * 0.001f;
    if (conf < PID_MIN_CONFIDENCE) conf = PID_MIN_CONFIDENCE;
    if (conf > 1.0f)                conf = 1.0f;

    float Kp = PID_KP_BASE * conf;
    float Ki = PID_KI_BASE * conf;

    if (pidLineFollow.deadbandOut == 0) {
        pidLineFollow.integral *= 0.95f;     // bleed off inside deadband
    }
    pidLineFollow.integral += errorM * dt;
    if (pidLineFollow.integral >  PID_INTEGRAL_LIMIT_M_S) pidLineFollow.integral =  PID_INTEGRAL_LIMIT_M_S;
    if (pidLineFollow.integral < -PID_INTEGRAL_LIMIT_M_S) pidLineFollow.integral = -PID_INTEGRAL_LIMIT_M_S;

    float pTerm  = Kp * errorM;
    float iTerm  = Ki * pidLineFollow.integral;
    float dTerm  = PID_KD_BASE * pidLineFollow.filteredDerivMps;
    float ffTerm = PID_KFF     * errorRateMps;

    // +error = line on right -> negative yaw (right turn)
    float yawFF = -(pTerm + iTerm + dTerm + ffTerm);

    float yawMeas  = 0.0f;
    bool  yawValid = false;

    if (unoMotionState.packetValid &&
        (unoMotionState.estimatorFlags & NANO_MOTION_V3_ESTIMATOR_VALID) &&
        (uint32_t)(nowUs - unoMotionState.receivedAtUs) < UNO_MOTION_TIMEOUT_US &&
        motorIsFiniteFloat(unoMotionState.correctedYawRateRadps)) {
        yawMeas  = unoMotionState.correctedYawRateRadps;
        yawValid = true;
    }

    float yawCmd = yawFF;
    if (yawValid) {
        yawCmd = yawFF + PID_KRATE * (yawFF - yawMeas);
    }

    if (yawCmd >  PID_YAW_LIMIT_RADPS) yawCmd =  PID_YAW_LIMIT_RADPS;
    if (yawCmd < -PID_YAW_LIMIT_RADPS) yawCmd = -PID_YAW_LIMIT_RADPS;

    pidLineFollow.lastYawCmd             = yawCmd;
    pidLineFollowDiag.lastErrorUm        = (float)posUm;
    pidLineFollowDiag.lastErrorRateUmps  = irPositionTrendUmPerSecond;
    pidLineFollowDiag.lastKp             = Kp;
    pidLineFollowDiag.lastKi             = Ki;
    pidLineFollowDiag.lastYawCmd         = yawCmd;

    return yawCmd;
}

float nanoLineTrackYawRate(
    float forwardSpeed,
    float ey,
    float epsi,
    float yawRate
) {
    // Arguments kept so the 3 existing call sites and the
    // junction logic are untouched. The old UNO-estimator law
    // is replaced by the IR-position PID.
    (void)forwardSpeed;
    (void)ey;
    (void)epsi;
    (void)yawRate;

    return computeLineFollowYawRate(micros());
}
// ============================================
// MAJOR 4 — NANO LOCAL JUNCTION REFERENCE
// ============================================

static float nanoWrapAngleRad(float angleRad) {

    const float PI_VALUE = 3.14159265f;
    const float TWO_PI_VALUE = 6.28318531f;

    while (angleRad > PI_VALUE) {
        angleRad -= TWO_PI_VALUE;
    }

    while (angleRad < -PI_VALUE) {
        angleRad += TWO_PI_VALUE;
    }

    return angleRad;
}


bool captureNanoJunctionTurnReference() {

    // 1. Require a locally classified junction
    // with an LSRB decision already stored.

    if (
        !irActiveJunction.active ||
        irActiveJunction.lifecycle !=
            IR_JUNCTION_LIFECYCLE_DECISION_READY ||
        irActiveJunction.selectedDirection ==
            IR_JUNCTION_EXIT_NONE
    ) {
        return false;
    }


    // 2. Validate the incoming estimator information.

    uint32_t nowUs = micros();

    if (
        !unoMotionState.packetValid ||
!(unoMotionState.estimatorFlags &
  NANO_MOTION_V3_ESTIMATOR_VALID)||

        (uint32_t)(
            nowUs - unoMotionState.receivedAtUs
        ) >= UNO_MOTION_TIMEOUT_US
    ) {
        return false;
    }


    // 3. Avoid capturing the same junction twice.

    if (
        nanoJunctionTurn.junctionId ==
            irActiveJunction.junctionId &&

        (
            nanoJunctionTurn.flags &
            NANO_LOCAL_TURN_REFERENCE_CAPTURED
        )
    ) {
        return true;
    }


    // 4. Retrieve the entry heading estimate.

        // Re-zero the heading reference at the junction. The robot is aligned with
    // the incoming line (IR PID), so the entry heading is 0 by definition.
    // The EKF absolute heading is not re-anchored on the UNO and drifts after
    // large turns (e.g. a dead-end U-turn), which corrupted later turn angles.
    nanoLineHeadingReferenceOffsetRad =
        nanoWrapAngleRad(unoMotionState.headingErrorRad);
    float entryHeading = 0.0f;

    float entryYawRate =
        unoMotionState.correctedYawRateRadps;

    if (
        !motorIsFiniteFloat(entryHeading) ||
        !motorIsFiniteFloat(entryYawRate)
    ) {
        return false;
    }


    // 5. Determine the nominal route angle.

    float routeAngle = 0.0f;
    float turnCompensation = 0.0f;

    switch (irActiveJunction.selectedDirection) {

        case IR_JUNCTION_EXIT_LEFT:

            routeAngle = 1.57079633f;

            turnCompensation =
                NANO_LOCAL_TURN_COMPENSATION_RAD;

            break;


        case IR_JUNCTION_EXIT_STRAIGHT:

            routeAngle = 0.0f;

            turnCompensation = 0.0f;

            break;


        case IR_JUNCTION_EXIT_RIGHT:

            routeAngle = -1.57079633f;

            turnCompensation =
                -NANO_LOCAL_TURN_COMPENSATION_RAD;

            break;


        default:

            return false;
    }


    // 6. Calculate the required physical rotation.

    float requiredTurn = nanoWrapAngleRad(
        (routeAngle - entryHeading) +
        turnCompensation
    );

    if (!motorIsFiniteFloat(requiredTurn)) {
        return false;
    }
    if (!motorIsFiniteFloat(requiredTurn)) {
        return false;
    }

  
    // 7. Initialize Nano-local turn progress.

    nanoJunctionTurn.junctionId =
        irActiveJunction.junctionId;
    nanoJunctionTurn.lastUpdateUs =
    unoMotionState.receivedAtUs;

nanoJunctionTurn.lastIntegratedSequence =
    unoMotionState.sequence;

nanoJunctionTurn.sequenceInitialized = true;
    nanoJunctionTurn.routeAngleRad =
    routeAngle;
    nanoJunctionTurn.requiredTurnRad =
        requiredTurn;

    nanoJunctionTurn.accumulatedTurnRad =
        0.0f;

    nanoJunctionTurn.remainingTurnRad =
        requiredTurn;

    nanoJunctionTurn.previousYawRateRadps =
        entryYawRate;

    nanoJunctionTurn.stableOutgoingSamples =
        0;

    nanoJunctionTurn.preTurnAdvanceDone =
        (irActiveJunction.selectedDirection == IR_JUNCTION_EXIT_STRAIGHT);

    nanoJunctionTurn.preTurnStartedUs =
        0;

    nanoJunctionTurn.flags =
        NANO_LOCAL_TURN_REFERENCE_CAPTURED;


    return true;
}
// ============================================
// MAJOR 4 — NANO LOCAL JUNCTION TURN PROGRESS
// ============================================

// ============================================
// MAJOR 4 — NANO LOCAL JUNCTION TURN PROGRESS
// A6 SEQUENCE-SYNCHRONIZED INTEGRATION
// ============================================

bool updateNanoJunctionTurnProgress() {

    // 1. Require an active junction reference
    // and locally started execution.

    const uint8_t requiredFlags =
        NANO_LOCAL_TURN_REFERENCE_CAPTURED |
        NANO_LOCAL_TURN_EXECUTION_STARTED;

    if (
        !irActiveJunction.active ||

        nanoJunctionTurn.junctionId !=
            irActiveJunction.junctionId ||

        (nanoJunctionTurn.flags & requiredFlags) !=
            requiredFlags
    ) {
        return false;
    }


    // 2. Do not recalculate completed turns, and wait
    // until pre-turn axle alignment advance finishes.

    if (
        nanoJunctionTurn.flags &
        NANO_LOCAL_TURN_TARGET_REACHED
    ) {
        return true;
    }

    if (!nanoJunctionTurn.preTurnAdvanceDone) {
        nanoJunctionTurn.sequenceInitialized = false;
        return false;
    }


    // 3. Validate estimator freshness.

    uint32_t nowUs = micros();

    if (
        !unoMotionState.packetValid ||

        !(unoMotionState.estimatorFlags &
  NANO_MOTION_V3_ESTIMATOR_VALID)||

        (uint32_t)(
            nowUs - unoMotionState.receivedAtUs
        ) >= UNO_MOTION_TIMEOUT_US
    ) {

        nanoJunctionTurn.sequenceInitialized = false;

        return false;
    }


    // 4. Read corrected yaw rate.

    float currentYawRate =
        unoMotionState.correctedYawRateRadps;

    if (!motorIsFiniteFloat(currentYawRate)) {

        nanoJunctionTurn.sequenceInitialized = false;

        return false;
    }


    // 5. Initialize after a communication gap.

    if (!nanoJunctionTurn.sequenceInitialized) {

        nanoJunctionTurn.lastIntegratedSequence =
            unoMotionState.sequence;

        nanoJunctionTurn.lastUpdateUs =
            unoMotionState.receivedAtUs;

        nanoJunctionTurn.previousYawRateRadps =
            currentYawRate;

        nanoJunctionTurn.sequenceInitialized = true;

        return false;
    }


    // 6. Integrate only a newly accepted A6 packet.

    if (
        unoMotionState.sequence ==
        nanoJunctionTurn.lastIntegratedSequence
    ) {
        return false;
    }


    // 7. Calculate interval between accepted samples.

    uint32_t elapsedUs =
        (uint32_t)(
            unoMotionState.receivedAtUs -
            nanoJunctionTurn.lastUpdateUs
        );

    if (
        elapsedUs == 0 ||
        elapsedUs >= UNO_MOTION_TIMEOUT_US
    ) {

        nanoJunctionTurn.lastIntegratedSequence =
            unoMotionState.sequence;

        nanoJunctionTurn.lastUpdateUs =
            unoMotionState.receivedAtUs;

        nanoJunctionTurn.previousYawRateRadps =
            currentYawRate;

        return false;
    }


    float dtSeconds =
        (float)elapsedUs * 1.0e-6f;


    // 8. Trapezoidal yaw integration.

    float deltaYawRad =

        0.5f *
        (
            nanoJunctionTurn.previousYawRateRadps +
            currentYawRate
        ) *
        dtSeconds;

    if (!motorIsFiniteFloat(deltaYawRad)) {
        return false;
    }


    // 9. Update accumulated rotation.

    nanoJunctionTurn.accumulatedTurnRad =
        nanoWrapAngleRad(
            nanoJunctionTurn.accumulatedTurnRad +
            deltaYawRad
        );


    // 10. Calculate remaining angle.

    nanoJunctionTurn.remainingTurnRad =
        nanoWrapAngleRad(
            nanoJunctionTurn.requiredTurnRad -
            nanoJunctionTurn.accumulatedTurnRad
        );


    // 11. Update integration history.

    nanoJunctionTurn.previousYawRateRadps =
        currentYawRate;

    nanoJunctionTurn.lastUpdateUs =
        unoMotionState.receivedAtUs;

    nanoJunctionTurn.lastIntegratedSequence =
        unoMotionState.sequence;


    // 12. Validate turning direction.

    bool correctDirection =

        fabsf(nanoJunctionTurn.requiredTurnRad)
            <= 0.13962634f ||

        (
            nanoJunctionTurn.accumulatedTurnRad *
            nanoJunctionTurn.requiredTurnRad
            > 0.0f
        );


    // 13. Determine local target completion:
    // either integrated angle reached tolerance OR
    // at least 65% of the turn is complete and the IR
    // center pair has cleanly acquired the outgoing line.

    bool isStraightExit =
        (irActiveJunction.selectedDirection == IR_JUNCTION_EXIT_STRAIGHT);

    float absTurnRad = fabsf(nanoJunctionTurn.accumulatedTurnRad);
    bool in90DegWindow =
        (absTurnRad >= 1.308997f) &&   // >= 75 deg
        (absTurnRad <= 1.832596f);     // <= 105 deg

    bool irCenterLineCaptured =
        in90DegWindow &&
        irSensorDataHealthy &&
        irCalibrationValid &&
        irMeasurementValid &&
        irLinePositionValid &&
        !irPatternAmbiguous &&
        (irCurrentSensorMask != 0x00) &&
        (irCurrentSensorMask != IR_MASK_FULL_JUNCTION);

    if (
        isStraightExit ||
        (
            correctDirection &&
            (
                fabsf(nanoJunctionTurn.remainingTurnRad)
                    <= NANO_LOCAL_TURN_TOLERANCE_RAD ||
                irCenterLineCaptured
            )
        )
    ) {

        nanoJunctionTurn.flags |=
            NANO_LOCAL_TURN_TARGET_REACHED;
    }

    return true;
}

// ============================================
// NANO-LOCAL DEAD-END U-TURN PROGRESS
// A6 V3 SEQUENCE-SYNCHRONIZED INTEGRATION
// ============================================

bool updateNanoDeadEndTurnProgress() {

    if (
        irDeadEndRecoveryState !=
        IR_DEAD_END_U_TURN
    ) {
        return false;
    }


    // Do not integrate after target completion.

    if (nanoDeadEndTurnTargetReachedLocal) {
        return true;
    }


    uint32_t nowUs = micros();


    // ====================================
    // 1. U-TURN SAFETY TIMEOUT
    // ====================================

    if (
        (uint32_t)(
            nowUs - nanoDeadEndStateStartedUs
        ) >= NANO_DEAD_END_UTURN_TIMEOUT_US
    ) {
        forceCompleteDeadEndRecovery(F("U-turn progress timeout"));
        return false;
    }


    // ====================================
    // 2. VALIDATE A6 ESTIMATOR DATA
    // ====================================

    if (
        !unoMotionState.packetValid ||

        !(unoMotionState.estimatorFlags &
          NANO_MOTION_V3_ESTIMATOR_VALID) ||

        (uint32_t)(
            nowUs - unoMotionState.receivedAtUs
        ) >= UNO_MOTION_TIMEOUT_US
    ) {

        nanoDeadEndTurnProgress.sequenceInitialized =
            false;

        return false;
    }


    float currentYawRate =
        unoMotionState.correctedYawRateRadps;

    if (!motorIsFiniteFloat(currentYawRate)) {

        nanoDeadEndTurnProgress.sequenceInitialized =
            false;

        return false;
    }


    // ====================================
    // 3. REINITIALIZE AFTER DATA GAP
    // ====================================

    if (
        !nanoDeadEndTurnProgress.sequenceInitialized
    ) {

        nanoDeadEndTurnProgress.lastIntegratedSequence =
            unoMotionState.sequence;

        nanoDeadEndTurnProgress.lastUpdateUs =
            unoMotionState.receivedAtUs;

        nanoDeadEndTurnProgress.previousYawRateRadps =
            currentYawRate;

        nanoDeadEndTurnProgress.sequenceInitialized =
            true;

        return false;
    }


    // ====================================
    // 4. USE EACH A6 SAMPLE ONLY ONCE
    // ====================================

    if (
        unoMotionState.sequence ==
        nanoDeadEndTurnProgress.lastIntegratedSequence
    ) {
        return false;
    }


    // ====================================
    // 5. SAMPLE TIME DIFFERENCE
    // ====================================

    uint32_t elapsedUs =

        (uint32_t)(
            unoMotionState.receivedAtUs -
            nanoDeadEndTurnProgress.lastUpdateUs
        );


    if (
        elapsedUs == 0 ||
        elapsedUs >= UNO_MOTION_TIMEOUT_US
    ) {

        nanoDeadEndTurnProgress.lastIntegratedSequence =
            unoMotionState.sequence;

        nanoDeadEndTurnProgress.lastUpdateUs =
            unoMotionState.receivedAtUs;

        nanoDeadEndTurnProgress.previousYawRateRadps =
            currentYawRate;

        return false;
    }


    float dtSeconds =
        (float)elapsedUs * 1.0e-6f;


    // ====================================
    // 6. TRAPEZOIDAL YAW INTEGRATION
    // ====================================

    float deltaYawRad =

        0.5f *
        (
            nanoDeadEndTurnProgress.previousYawRateRadps +
            currentYawRate
        ) *
        dtSeconds;


    if (!motorIsFiniteFloat(deltaYawRad)) {
        return false;
    }


    // Do not wrap accumulated rotation here.
    // The target is a continuous signed 180-degree turn.

    nanoDeadEndTurnProgress.accumulatedTurnRad +=
        deltaYawRad;


    // ====================================
    // 7. REMAINING U-TURN ANGLE
    // ====================================

    nanoDeadEndTurnProgress.remainingTurnRad =

        nanoDeadEndTurnProgress.requiredTurnRad -

        nanoDeadEndTurnProgress.accumulatedTurnRad;


    // ====================================
    // 8. UPDATE SAMPLE HISTORY
    // ====================================

    nanoDeadEndTurnProgress.previousYawRateRadps =
        currentYawRate;

    nanoDeadEndTurnProgress.lastUpdateUs =
        unoMotionState.receivedAtUs;

    nanoDeadEndTurnProgress.lastIntegratedSequence =
        unoMotionState.sequence;


    // ====================================
    // 9. CHECK SIGNED TURN PROGRESS
    // ====================================

    float directedProgress =

        nanoDeadEndTurnProgress.accumulatedTurnRad *

        (
            nanoDeadEndTurnProgress.requiredTurnRad > 0.0f
            ? 1.0f
            : -1.0f
        );


    bool in180DegWindow =
        (directedProgress >= 2.879793f) &&   // >= 165 deg
        (directedProgress <= 3.403392f);     // <= 195 deg

    bool irCenterLineCaptured =
        in180DegWindow &&
        irSensorDataHealthy &&
        irCalibrationValid &&
        irMeasurementValid &&
        irLinePositionValid &&
        !irPatternAmbiguous &&
        (irCurrentSensorMask != 0x00) &&
        (irCurrentSensorMask != IR_MASK_FULL_JUNCTION);

    if (
        directedProgress >=
        (
            fabsf(
                nanoDeadEndTurnProgress.requiredTurnRad
            ) -

            NANO_LOCAL_TURN_TOLERANCE_RAD
        ) ||
        irCenterLineCaptured
    ) {

        nanoDeadEndTurnTargetReachedLocal = true;
    }

    return true;
}

// ============================================
// MAJOR 4 — NANO LOCAL OUTGOING-LINE ANCHORING
// ============================================

bool updateNanoJunctionOutgoingAnchoring(
    bool sampleHealthy
) {

    // ====================================
    // 1. REQUIRE ACTIVE JUNCTION
    // ====================================

    if (!irActiveJunction.active) {
        return false;
    }


    // Do not repeat an already completed anchor.

    if (
        nanoJunctionTurn.flags &
        NANO_LOCAL_TURN_OUTGOING_ANCHORED
    ) {
        return true;
    }


    // ====================================
    // 2. REQUIRE LOCAL TURN COMPLETION
    // ====================================

    const uint8_t requiredFlags =

        NANO_LOCAL_TURN_REFERENCE_CAPTURED |
        NANO_LOCAL_TURN_EXECUTION_STARTED |
        NANO_LOCAL_TURN_TARGET_REACHED;

    if (
        irActiveJunction.lifecycle !=
            IR_JUNCTION_LIFECYCLE_EXECUTING ||

        (nanoJunctionTurn.flags & requiredFlags) !=
            requiredFlags
    ) {

        nanoJunctionTurn.stableOutgoingSamples = 0;

        return false;
    }


    // ====================================
    // 3. VALIDATE ESTIMATOR FRESHNESS
    // ====================================

    uint32_t nowUs = micros();

    if (
        !unoMotionState.packetValid ||

        !(unoMotionState.estimatorFlags &
          NANO_MOTION_V3_ESTIMATOR_VALID) ||

        (uint32_t)(
            nowUs - unoMotionState.receivedAtUs
        ) >= UNO_MOTION_TIMEOUT_US
    ) {

        nanoJunctionTurn.stableOutgoingSamples = 0;

        return false;
    }


    // ====================================
    // 4. VALIDATE PHYSICAL IR OBSERVATION
    // ====================================

    bool anyCenterActive = (irCurrentSensorMask & 0x0CU) != 0;

    bool validTrackedState =
        (irLineState == IR_STATE_CENTERED) ||
        (irLineState == IR_STATE_LINE_LEFT) ||
        (irLineState == IR_STATE_LINE_RIGHT);

    bool stableOutgoingLine =
        sampleHealthy &&
        irMeasurementValid &&
        irLinePositionValid &&
        irPositionSupportValid &&
        !irPatternAmbiguous &&
        validTrackedState &&
        irCurrentSensorMask != 0x00 &&
        irCurrentSensorMask != IR_MASK_FULL_JUNCTION &&
        anyCenterActive &&
        irCombinedConfidence >= 124U;

    // Fallback: if turn target was reached over 0.5 s ago and line is
    // still not anchored, release so we never block the next junction.
    static uint32_t targetReachedSinceUs = 0;
    static uint16_t targetReachedId = 0;
    if (targetReachedId != irActiveJunction.junctionId) {
        targetReachedId = irActiveJunction.junctionId;
        targetReachedSinceUs = nowUs;
    }
    bool anchorTimedOut = ((uint32_t)(nowUs - targetReachedSinceUs) >= 500000UL);

    if (!stableOutgoingLine && !anchorTimedOut) {
        nanoJunctionTurn.stableOutgoingSamples = 0;
        return false;
    }

    // ====================================
    // 5. TEMPORAL CONFIRMATION (2 samples)
    // ====================================

    if (!anchorTimedOut) {
        if (nanoJunctionTurn.stableOutgoingSamples < 2) {
            nanoJunctionTurn.stableOutgoingSamples++;
        }
        if (nanoJunctionTurn.stableOutgoingSamples < 2) {
            return false;
        }
    }


    // ====================================
    // 6. RE-ANCHOR LOCAL PATH HEADING
    // ====================================

    float newHeadingReference =

        nanoWrapAngleRad(
            nanoLineHeadingReferenceOffsetRad +
            nanoJunctionTurn.routeAngleRad
        );


    if (!motorIsFiniteFloat(newHeadingReference)) {
        return false;
    }


    nanoLineHeadingReferenceOffsetRad =
        newHeadingReference;


    // ====================================
    // 7. MARK LOCAL OUTGOING ANCHOR
    // ====================================

    nanoJunctionTurn.flags |=
        NANO_LOCAL_TURN_OUTGOING_ANCHORED;


    // ====================================
    // 8. MARK LOCAL JUNCTION COMPLETION
    // ====================================

    irActiveJunction.turnExecutionComplete = true;

    irActiveJunction.executionCompletedAtUs =
        micros();

    irActiveJunction.lifecycle =
        IR_JUNCTION_LIFECYCLE_COMPLETED;


    // ====================================
    // 9. RETAIN COMPLETION IN A5 TELEMETRY
    // ====================================

    nanoJunctionCompletionFramesRemaining =
        NANO_JUNCTION_COMPLETION_TELEMETRY_FRAMES;

    if (irActiveJunction.selectedDirection == IR_JUNCTION_EXIT_LEFT ||
        irActiveJunction.selectedDirection == IR_JUNCTION_EXIT_RIGHT) {
        startPostTurnHalt20ms();
    }

    return true;
}

// ========================================
// LINE-LOST SAFETY
// Stop if the robot has been driving forward with no valid line
// (approach / post-turn / straight-exit branches) for too long.
// ========================================
const uint32_t NANO_LINE_LOST_STOP_US = 600000UL;   // 0.6 s

static uint32_t nanoLineLostSinceUs = 0;
static uint32_t nanoLineLostLastCheckUs = 0;

static bool nanoLineLostTimeout(bool drivingWithoutLine) {
    uint32_t now = micros();
    // Not evaluated for > 50 ms (turning / stopped): start fresh.
    if (nanoLineLostLastCheckUs == 0 ||
        (uint32_t)(now - nanoLineLostLastCheckUs) > 50000UL) {
        nanoLineLostSinceUs = 0;
    }
    nanoLineLostLastCheckUs = now;

    if (!drivingWithoutLine) {
        nanoLineLostSinceUs = 0;
        return false;
    }
    if (nanoLineLostSinceUs == 0) {
        nanoLineLostSinceUs = (now == 0) ? 1 : now;
        return false;
    }
    return (uint32_t)(now - nanoLineLostSinceUs) >= NANO_LINE_LOST_STOP_US;
}

// ========================================
// JUNCTION PIVOT-TURN TUNING
// After pre-turn axle alignment, rotate tightly around the intersection
// center so the robot lands directly on the outgoing line.
// ========================================
const float NANO_JUNCTION_ARC_RADIUS_M      = 0.0f;
const float NANO_JUNCTION_ARC_MAX_YAW_RADPS = 0.95f;
const float NANO_JUNCTION_ARC_MIN_YAW_RADPS = 0.55f;
const float NANO_JUNCTION_ARC_MIN_SPEED_MPS = 0.0f;

// ========================================
// MAJOR 4 — NANO MOTION DECISION ENGINE
// ========================================

bool computeNanoLineFollowingCommand() {

    // ====================================
    // 1. RESET DECISION OUTPUTS
    // ====================================

    nanoLineDecision.forwardSpeedMps = 0.0f;
    nanoLineDecision.desiredYawRateRadps = 0.0f;

    nanoLineDecision.executionMotion = SPI_MOTION_STOPPED;

    nanoLineDecision.valid = false;
    nanoLineDecision.requestExecutionStart = false;


    // ====================================
    // 2. LOCAL MOTOR ARMING
    // ====================================

    if (!nanoMotorControlArmed) {
        return false;
    }


    // ====================================
    // 3. ESTIMATOR VALIDATION
    // ====================================

    uint8_t estimatorFlags =
        unoMotionState.estimatorFlags;

    if (
        !unoMotionState.packetValid ||

        !(estimatorFlags &
          NANO_MOTION_V3_ESTIMATOR_VALID) ||

        (uint32_t)(
            micros() - unoMotionState.receivedAtUs
        ) >= UNO_MOTION_TIMEOUT_US
    ) {
        return false;
    }


    // ====================================
    // 4. SENSOR VALIDATION
    // ====================================

    if (
        !irSensorDataHealthy ||
        !irCalibrationValid ||
        irDeadEndRecoveryState != IR_DEAD_END_IDLE
    ) {
        return false;
    }


    // ====================================
    // 5. ESTIMATED MOTION VALUES
    // ====================================

    float ey = unoMotionState.lateralErrorM;
    float epsi =
    nanoWrapAngleRad(
        unoMotionState.headingErrorRad -
        nanoLineHeadingReferenceOffsetRad
    );

    float yawRate =
        unoMotionState.correctedYawRateRadps;

    if (
        !motorIsFiniteFloat(ey) ||
        !motorIsFiniteFloat(epsi) ||
        !motorIsFiniteFloat(yawRate)
    ) {
        return false;
    }


    // ====================================
    // 6. LOCAL LINE VALIDITY
    // ====================================

    bool lineValid =

        irSensorDataHealthy &&
        irCalibrationValid &&
        irMeasurementValid &&
        irLinePositionValid &&
        irPositionSupportValid &&
        !irPatternAmbiguous &&

        (uint8_t)irLineState >= 5 &&
        (uint8_t)irLineState <= 7 &&

        irCombinedConfidence >= 124U;


    // ====================================
    // 7. LOCAL JUNCTION STATE
    // ====================================

    bool junctionActive =
        irActiveJunction.active;

    bool pathEvent =
        irPathEventLatched;

    uint8_t lifecycle =
        (uint8_t)irActiveJunction.lifecycle;

    uint8_t direction =
        (uint8_t)irActiveJunction.selectedDirection;


    float forwardSpeed = 0.10f;
    float desiredYawRate = 0.0f;
    bool drivingWithoutLine = false;


    // ====================================
    // 8. JUNCTION APPROACH / PATH EVENT
    // ====================================

    bool approachingEvent =

        junctionActive
        ?
        (
            lifecycle >= IR_JUNCTION_LIFECYCLE_DETECTED &&
            lifecycle <= IR_JUNCTION_LIFECYCLE_CLASSIFIED
        )
        :
        pathEvent;


    // ====================================
    // 9. MOTION DECISION
    // ====================================

    if (approachingEvent) {

        nanoLineDecision.executionMotion =
            SPI_MOTION_FORWARD;

        if (lineValid) {

            desiredYawRate =
                nanoLineTrackYawRate(
                    forwardSpeed,
                    ey,
                    epsi,
                    yawRate
                );
        }
        else {

            forwardSpeed = 0.08f;
            drivingWithoutLine = true;

            desiredYawRate =
                -0.30f * epsi
                -0.12f * yawRate;
        }
    }

    else if (junctionActive) {

        // Validate local junction lifecycle.

        if (
            lifecycle != IR_JUNCTION_LIFECYCLE_DECISION_READY &&
            lifecycle != IR_JUNCTION_LIFECYCLE_EXECUTING &&
            lifecycle != IR_JUNCTION_LIFECYCLE_COMPLETED
        ) {
            return false;
        }


        // Require Nano-local reference.

        bool localReferenceCaptured =

            nanoJunctionTurn.junctionId ==
                irActiveJunction.junctionId &&

            (
                nanoJunctionTurn.flags &
                NANO_LOCAL_TURN_REFERENCE_CAPTURED
            );

        if (!localReferenceCaptured) {
            return false;
        }


        // Determine execution direction.

        if (
            direction == IR_JUNCTION_EXIT_LEFT ||
            direction == IR_JUNCTION_EXIT_RIGHT
        ) {

            nanoLineDecision.executionMotion =
                SPI_MOTION_TURNING;
        }

        else if (
            direction == IR_JUNCTION_EXIT_STRAIGHT
        ) {

            nanoLineDecision.executionMotion =
                SPI_MOTION_FORWARD;
        }

        else {

            return false;
        }


        // Read Nano-local execution state.

        bool executionStarted =

            nanoJunctionTurn.flags &
            NANO_LOCAL_TURN_EXECUTION_STARTED;


        // Request local execution start.

        if (
            lifecycle ==
            IR_JUNCTION_LIFECYCLE_DECISION_READY
        ) {

            if (!executionStarted) {

                nanoLineDecision.requestExecutionStart = true;
            }
        }


        // Validate execution state.

        if (
            lifecycle == IR_JUNCTION_LIFECYCLE_EXECUTING &&
            !executionStarted
        ) {
            return false;
        }


        bool targetReached =

            nanoJunctionTurn.flags &
            NANO_LOCAL_TURN_TARGET_REACHED;


        bool outgoingAnchored =

            nanoJunctionTurn.flags &
            NANO_LOCAL_TURN_OUTGOING_ANCHORED;


        // Completed lifecycle requires outgoing anchoring.

        if (
            lifecycle == IR_JUNCTION_LIFECYCLE_COMPLETED &&
            !outgoingAnchored
        ) {
            return false;
        }


        // Apply junction turn control.

        if (!targetReached) {

            if (
                direction == IR_JUNCTION_EXIT_LEFT ||
                direction == IR_JUNCTION_EXIT_RIGHT
            ) {
                // Phase A: Advance straight so the wheel axle reaches
                // the intersection center before starting the turn.
                if (!nanoJunctionTurn.preTurnAdvanceDone) {
                    if (nanoJunctionTurn.preTurnStartedUs == 0) {
                        nanoJunctionTurn.preTurnStartedUs = micros();
                    }

                    if ((uint32_t)(micros() - nanoJunctionTurn.preTurnStartedUs)
                        < NANO_LOCAL_TURN_PRE_ADVANCE_US) {
                        nanoLineDecision.executionMotion = SPI_MOTION_FORWARD;
                        forwardSpeed = 0.10f;
                        desiredYawRate = -0.15f * yawRate;
                    }
                    else {
                        nanoJunctionTurn.preTurnAdvanceDone = true;
                        nanoJunctionTurn.accumulatedTurnRad = 0.0f;
                        nanoJunctionTurn.remainingTurnRad =
                            nanoJunctionTurn.requiredTurnRad;
                        nanoJunctionTurn.sequenceInitialized = false;
                    }
                }

                // Phase B: Tight pivot turn around the intersection center.
                if (nanoJunctionTurn.preTurnAdvanceDone) {
                    float rem = nanoJunctionTurn.remainingTurnRad;

                    float w = 2.0f * fabsf(rem);

                    if (w < NANO_JUNCTION_ARC_MIN_YAW_RADPS)
                        w = NANO_JUNCTION_ARC_MIN_YAW_RADPS;

                    if (w > NANO_JUNCTION_ARC_MAX_YAW_RADPS)
                        w = NANO_JUNCTION_ARC_MAX_YAW_RADPS;

                    forwardSpeed = w * NANO_JUNCTION_ARC_RADIUS_M;

                    if (forwardSpeed < NANO_JUNCTION_ARC_MIN_SPEED_MPS)
                        forwardSpeed = NANO_JUNCTION_ARC_MIN_SPEED_MPS;

                    desiredYawRate = (rem >= 0.0f) ? w : -w;
                }
            }

            else {

                // Straight junction: original behaviour.

                forwardSpeed = 0.07f;

                desiredYawRate =

                    2.0f *
                    nanoJunctionTurn.remainingTurnRad

                    - 0.25f * yawRate;
            }
        }

        else if (
            direction == IR_JUNCTION_EXIT_STRAIGHT ||
            outgoingAnchored
        ) {

            if (lineValid) {

                forwardSpeed = 0.10f;

                desiredYawRate =
                    nanoLineTrackYawRate(
                        forwardSpeed,
                        ey,
                        epsi,
                        yawRate
                    );
            }
            else {

                forwardSpeed = 0.06f;
                drivingWithoutLine = true;

                desiredYawRate =
                    -0.12f * yawRate;
            }
        }

        else {

            // 90-deg turn target reached: use PID to orient onto any visible line,
            // or sweep within the 75-105 deg window if still blind.
            if (lineValid || (irCurrentSensorMask != 0x00 && irLinePositionValid)) {
                forwardSpeed = 0.06f;
                desiredYawRate =
                    nanoLineTrackYawRate(
                        forwardSpeed,
                        ey,
                        epsi,
                        yawRate
                    );
            }
            else {
                forwardSpeed = 0.0f;
                drivingWithoutLine = true;
                float absTurn = fabsf(nanoJunctionTurn.accumulatedTurnRad);
                bool turnPositive = (nanoJunctionTurn.requiredTurnRad >= 0.0f);
                if (absTurn > 1.832596f) {          // past 105 deg: sweep back
                    turnPositive = !turnPositive;
                }
                desiredYawRate = turnPositive ? 0.55f : -0.55f;
            }
        }
    }

    else {

        // Normal line following.

        if (!lineValid) {
            return false;
        }

        nanoLineDecision.executionMotion =
            SPI_MOTION_FORWARD;

        desiredYawRate =
            nanoLineTrackYawRate(
                forwardSpeed,
                ey,
                epsi,
                yawRate
            );
    }


    // ====================================
    // 9b. LINE-LOST SAFETY STOP
    // ====================================

    if (nanoLineLostTimeout(drivingWithoutLine)) {
        nanoLineDecision.forwardSpeedMps = 0.0f;
        nanoLineDecision.desiredYawRateRadps = 0.0f;
        nanoLineDecision.valid = false;
        return false;
    }


    // ====================================
    // 10. YAW-RATE LIMIT
    // ====================================

    if (desiredYawRate > 1.5f)
        desiredYawRate = 1.5f;

    else if (desiredYawRate < -1.5f)
        desiredYawRate = -1.5f;


    // ====================================
    // 11. PUBLISH LOCAL DECISION
    // ====================================

    nanoLineDecision.forwardSpeedMps =
        forwardSpeed;

    nanoLineDecision.desiredYawRateRadps =
        desiredYawRate;

    nanoLineDecision.valid = true;

    return true;
}

// ========================================
// NANO-LOCAL DEAD-END MOTION DECISION
// ========================================

bool computeNanoDeadEndRecoveryCommand() {

    nanoLineDecision.forwardSpeedMps = 0.0f;

    nanoLineDecision.desiredYawRateRadps = 0.0f;

    nanoLineDecision.executionMotion =
        SPI_MOTION_STOPPED;

    nanoLineDecision.valid = false;

    nanoLineDecision.requestExecutionStart = false;


    // ====================================
    // 1. LOCAL ARMING AND SENSOR HEALTH
    // ====================================

    if (
        !nanoMotorControlArmed ||
        !irSensorDataHealthy ||
        !irCalibrationValid
    ) {
        return false;
    }


    // ====================================
    // 2. VALIDATE FRESH A6 ESTIMATES
    // ====================================

    uint32_t nowUs = micros();

    if (
        !unoMotionState.packetValid ||

        !(unoMotionState.estimatorFlags &
          NANO_MOTION_V3_ESTIMATOR_VALID) ||

        (uint32_t)(
            nowUs - unoMotionState.receivedAtUs
        ) >= UNO_MOTION_TIMEOUT_US
    ) {
        return false;
    }


    float yawRate =
        unoMotionState.correctedYawRateRadps;

    if (!motorIsFiniteFloat(yawRate)) {
        return false;
    }


    // ====================================
    // 3. REVERSE SEARCH
    // ====================================

    if (
        irDeadEndRecoveryState ==
        IR_DEAD_END_REVERSE_SEARCH
    ) {

        float reverseYawCommand =

            -NANO_DEAD_END_REVERSE_YAW_DAMPING *
            yawRate;


        if (
            reverseYawCommand >
            NANO_DEAD_END_REVERSE_MAX_YAW_RATE
        ) {

            reverseYawCommand =
                NANO_DEAD_END_REVERSE_MAX_YAW_RATE;
        }

        else if (
            reverseYawCommand <
            -NANO_DEAD_END_REVERSE_MAX_YAW_RATE
        ) {

            reverseYawCommand =
                -NANO_DEAD_END_REVERSE_MAX_YAW_RATE;
        }


        nanoLineDecision.forwardSpeedMps =
            -NANO_DEAD_END_REVERSE_SPEED_MPS;

        nanoLineDecision.desiredYawRateRadps =
            reverseYawCommand;

        nanoLineDecision.executionMotion =
            SPI_MOTION_RECOVERING;
    }


    // ====================================
    // 4. U-TURN
    // ====================================

    else if (
        irDeadEndRecoveryState ==
        IR_DEAD_END_U_TURN
    ) {

        nanoLineDecision.forwardSpeedMps = 0.0f;
        nanoLineDecision.executionMotion = SPI_MOTION_TURNING;

        if (nanoDeadEndTurnTargetReachedLocal) {
            if (irCurrentSensorMask == 0x00) {
                // Sweep within 165-195 deg window to reacquire the line.
                float absTurn = fabsf(nanoDeadEndTurnProgress.accumulatedTurnRad);
                bool sweepRight = (absTurn > 3.403392f)
                    ? !irDeadEndUturnTurnRight
                    : irDeadEndUturnTurnRight;
                nanoLineDecision.desiredYawRateRadps =
                    sweepRight ? -0.60f : 0.60f;
            }
            else if (
                irLineState != IR_STATE_CENTERED &&
                irLinePositionValid &&
                irMeasurementValid
            ) {
                // Use PID to orient the robot cleanly onto the reacquired line.
                nanoLineDecision.forwardSpeedMps = 0.04f;
                nanoLineDecision.desiredYawRateRadps =
                    computeLineFollowYawRate(micros());
            }
            else {
                // Centered on the line: hold still while confirmation completes.
                return false;
            }
        }
        else {
            nanoLineDecision.desiredYawRateRadps =

                irDeadEndUturnTurnRight
                ? -NANO_DEAD_END_UTURN_YAW_RATE_RADPS
                :  NANO_DEAD_END_UTURN_YAW_RATE_RADPS;
        }
    }


    // ====================================
    // 5. ALL OTHER RECOVERY STATES
    // MOTORS REMAIN STOPPED
    // ====================================

    else {

        return false;
    }


    nanoLineDecision.valid = true;

    return true;
}

// ========================================
// MAJOR 4 — NANO AUTONOMOUS MOTOR CONTROLLER
// LOCAL DECISION -> L298N
// ========================================


void updateNanoLocalMotorController() {

    // Manual bench testing has priority.

    if (
        motorBenchTestEnabled ||
        motorBenchPulseActive
    ) {
        return;
    }


    // Local arming.

    if (!nanoMotorControlArmed) {

        motorDriverStop();

        motorCommandRunning = false;

        return;
    }
        if (postTurnHaltUntilUs != 0) {
        if ((int32_t)(micros() - postTurnHaltUntilUs) < 0) {
            motorDriverStop();
            motorCommandRunning = false;
            return;
        }
        postTurnHaltUntilUs = 0;
    }
// ========================================
// DEAD-END RECOVERY MOTOR CONTROL
// NANO OWNS THE COMPLETE SEQUENCE
// ========================================

if (
    irDeadEndRecoveryState !=
    IR_DEAD_END_IDLE
) {

    // Calculate the locally selected recovery motion.

    if (!computeNanoDeadEndRecoveryCommand()) {

        motorDriverStop();

        motorCommandRunning = false;

        return;
    }


    // Enable L298N.

    if (!motorDriverEnabled) {

        motorDriverSetEnabled(true);
    }


    // Apply reverse-search or U-turn command.

    if (!setDifferentialDriveCommand(
            nanoLineDecision.forwardSpeedMps,
            nanoLineDecision.desiredYawRateRadps
        )) {

        motorDriverStop();

        motorCommandRunning = false;

        return;
    }


    // Update motor activity and local watchdog.

    motorCommandRunning = true;

    nanoLocalMotorOutputActive = true;

    nanoLocalMotorLastUpdateUs = micros();

    return;
}

    // Calculate local navigation decision.

    if (
        !computeNanoLineFollowingCommand() ||
        !nanoLineDecision.valid
    ) {

        motorDriverStop();

        motorCommandRunning = false;

        return;
    }


    // Enable L298N.

    if (!motorDriverEnabled) {

        motorDriverSetEnabled(true);
    }


    // Apply local differential-drive command.

    if (!setDifferentialDriveCommand(
            nanoLineDecision.forwardSpeedMps,
            nanoLineDecision.desiredYawRateRadps
        )) {

        motorDriverStop();

        motorCommandRunning = false;

        return;
    }


    // Confirm actual local junction execution
    // after the motor command has been accepted.

    if (
        nanoLineDecision.requestExecutionStart &&

        irActiveJunction.active &&

        irActiveJunction.lifecycle ==
            IR_JUNCTION_LIFECYCLE_DECISION_READY &&

        nanoJunctionTurn.junctionId ==
            irActiveJunction.junctionId &&

        (
            nanoJunctionTurn.flags &
            NANO_LOCAL_TURN_REFERENCE_CAPTURED
        )
    ) {

        nanoJunctionTurn.accumulatedTurnRad = 0.0f;

        nanoJunctionTurn.remainingTurnRad =
            nanoJunctionTurn.requiredTurnRad;

        nanoJunctionTurn.previousYawRateRadps =
            unoMotionState.correctedYawRateRadps;

        nanoJunctionTurn.lastUpdateUs =
            unoMotionState.receivedAtUs;

        nanoJunctionTurn.lastIntegratedSequence =
            unoMotionState.sequence;

        nanoJunctionTurn.sequenceInitialized = true;

        nanoJunctionTurn.stableOutgoingSamples = 0;

        nanoJunctionTurn.preTurnStartedUs = micros();

        nanoJunctionTurn.flags |=
            NANO_LOCAL_TURN_EXECUTION_STARTED;
        irActiveJunction.turnCommandSent = true;
        irActiveJunction.lifecycle =
            IR_JUNCTION_LIFECYCLE_EXECUTING;
    }


    // Refresh the local motor watchdog.

    motorCommandRunning = true;

    nanoLocalMotorOutputActive = true;

    nanoLocalMotorLastUpdateUs = micros();
}
// ========================================
// NANO LOCAL MOTOR OUTPUT WATCHDOG
// ========================================

void updateNanoLocalMotorWatchdog() {

    // Manual bench test has independent ownership.

    if (
        motorBenchTestEnabled ||
        motorBenchPulseActive
    ) {
        return;
    }


    if (!nanoLocalMotorOutputActive) {
        return;
    }


    uint32_t nowUs = micros();

    if (
        (uint32_t)(
            nowUs - nanoLocalMotorLastUpdateUs
        ) >= NANO_LOCAL_MOTOR_TIMEOUT_US
    ) {

        motorDriverStop();

        motorCommandRunning = false;
    }
}
// ========================================
// IR SENSOR DIAGNOSTICS — ARMING DEBUG
// Prints once per second
// ========================================

// ========================================
// JUNCTION TIMEOUT WATCHDOG
// ========================================
const uint32_t JUNCTION_TIMEOUT_US = 1000000UL;       // 1 s: straight / unfinished states
const uint32_t JUNCTION_TURN_TIMEOUT_US = 1500000UL;  // pre-turn advance + pivot + anchor

void releaseActiveJunctionLocally() {
    irActiveJunction.active = false;
    irActiveJunction.recoveryRequired = false;
    irActiveJunction.turnCommandSent = false;
    irActiveJunction.turnExecutionComplete = false;
    irActiveJunction.completionAcknowledged = false;

    irJunctionState = IR_JUNCTION_STATE_NONE;
    irJunctionAvailableExits = IR_JUNCTION_EXIT_NONE;
    irJunctionType = IR_JUNCTION_NONE;
    irJunctionSelectedDirection = IR_JUNCTION_EXIT_NONE;
    irJunctionCandidateCount = 0;
    irJunctionLineLossCount = 0;
    irJunctionStraightReacquireCount = 0;
    irJunctionCaptureMask = 0;
    irJunctionEntryMask = 0;
    irJunctionCandidateStartedUs = 0;

    irPathEventLatched = false;
    irPathEvent = IR_PATH_EVENT_NONE;
    irPathEventCaptureMask = 0;
    irPathEventTimestampUs = 0;
    irPathCandidateStartMask = 0;
    irPathCandidateStartedUs = 0;
    irPathCandidateRearmRequired = false;
    irPathExpiredCandidateMask = 0;
    irStraightRightCenteredCount = 0;

    irDeadEndRouteEventGuard = true;
    irDeadEndDetectionArmed = false;
    irDeadEndLineLossCount = 0;

    irPreviousSensorMask = irCurrentSensorMask;
    irPreviousSensorMaskValid = true;

    nanoJunctionTurn = {};
    nanoJunctionExecutionStartRequest = false;
    nanoJunctionCompletionFramesRemaining = 0;
    nanoLineLostSinceUs = 0;
}


void updateJunctionTimeoutWatchdog() {
    static uint16_t trackedId = 0;
    static uint32_t startedUs = 0;
    static bool tracking = false;

    if (!irActiveJunction.active) {
        tracking = false;
        return;
    }

    uint32_t nowUs = micros();

    // Start timing when a new junction record appears.
    if (!tracking || trackedId != irActiveJunction.junctionId) {
        tracking = true;
        trackedId = irActiveJunction.junctionId;
        startedUs = nowUs;
        return;
    }

    bool isTurn =
        irActiveJunction.selectedDirection == IR_JUNCTION_EXIT_LEFT ||
        irActiveJunction.selectedDirection == IR_JUNCTION_EXIT_RIGHT;

    uint32_t limitUs = isTurn ? JUNCTION_TURN_TIMEOUT_US
                              : JUNCTION_TIMEOUT_US;

    if ((uint32_t)(nowUs - startedUs) >= limitUs) {
        Serial.print(F("JUNCTION TIMEOUT id="));
        Serial.print(irActiveJunction.junctionId);
        Serial.print(F(" lifecycle="));
        Serial.println((uint8_t)irActiveJunction.lifecycle);

        releaseActiveJunctionLocally();
        tracking = false;
    }
}
// ========================================
// DEAD-END WATCHDOG (junction-aware)
// ========================================
const uint32_t DEAD_END_BLIND_LOSS_US        = 50000UL;  // loss must last this long
const uint32_t DEAD_END_FAULT_CLEAR_US       = 1000000UL; // FAULT auto-clears after 1 s
const uint32_t DEAD_END_JUNCTION_MEMORY_US   = 250000UL;  // junction seen this recently -> not a dead end
const uint32_t DEAD_END_TRACK_MEMORY_US      = 800000UL;  // must have tracked normally this recently

// 5 or 6 sensors active = junction/branch pattern (0x1F, 0x3E, 0x3F ...)
inline bool irMaskIsJunctionWide(uint8_t mask) {
    return __builtin_popcount(mask & 0x3F) >= 5;
}
// L298N fast brake: both inputs HIGH with the enable pins on shorts the motor
// terminals, which stops far faster than a coast (ENA/ENB = 0).
const uint16_t DEAD_END_BRAKE_MS = 40;   // 0 disables; tune 30-80

void deadEndActiveBrake() {
    if (DEAD_END_BRAKE_MS == 0) return;

    digitalWrite(L298_IN1, HIGH);
    digitalWrite(L298_IN2, HIGH);
    digitalWrite(L298_IN3, HIGH);
    digitalWrite(L298_IN4, HIGH);
    analogWrite(L298_ENA, 255);
    analogWrite(L298_ENB, 255);

    delay(DEAD_END_BRAKE_MS);

    motorOutputsOff();   // the reverse command re-drives the pins next cycle
}
void updateDeadEndWatchdog() {
    static bool inFault = false;
    static uint32_t faultStartUs = 0;

    static bool junctionSeen = false;
    static uint32_t lastJunctionSeenUs = 0;
    static bool trackSeen = false;
    static uint32_t lastTrackUs = 0;

    static bool lossActive = false;
    static bool lossAccepted = false;
    static bool lossRejectReported = false;
    static uint32_t lossStartUs = 0;

    uint32_t nowUs = micros();

    // ---- 1. FAULT must never lock the robot ----
    if (irDeadEndRecoveryState == IR_DEAD_END_FAULT) {
        lossActive = false;
        if (!inFault) {
            inFault = true;
            faultStartUs = nowUs;
        }
        else if ((uint32_t)(nowUs - faultStartUs) >= DEAD_END_FAULT_CLEAR_US) {
            irDeadEndRecoveryState = IR_DEAD_END_IDLE;
            irDeadEndReacquireCount = 0;
            irDeadEndLineLossCount = 0;
            nanoDeadEndTurnTargetReachedLocal = false;
            nanoDeadEndTurnProgress = {};
            nanoDeadEndStateStartedUs = 0;
            nanoDeadEndCompletionFramesRemaining = 0;
            irDeadEndDetectionArmed = false;
            irDeadEndRouteEventGuard = true;
            junctionSeen = false;
            trackSeen = false;
            inFault = false;
        }
        return;
    }
    inFault = false;

    // Recovery already running (reverse / reacquire / U-turn / complete).
    if (irDeadEndRecoveryState != IR_DEAD_END_IDLE) {
        lossActive = false;
        junctionSeen = false;
        trackSeen = false;
        return;
    }

    // ---- 2. Update what the robot has recently seen ----
    bool wide = irMaskIsJunctionWide(irCurrentSensorMask);

    // Junction context: anything where losing the line is expected.
    // Unlatched path-event candidates are excluded so edge noise at the end
    // of a dead-end line does not suppress dead-end detection.
    bool junctionContext =
        wide ||
        (irJunctionState != IR_JUNCTION_STATE_NONE) ||
        (
            irActiveJunction.active &&
            (
                irActiveJunction.lifecycle < IR_JUNCTION_LIFECYCLE_DECISION_READY ||
                irActiveJunction.selectedDirection != IR_JUNCTION_EXIT_STRAIGHT
            )
        );

    if (junctionContext) {
        junctionSeen = true;
        lastJunctionSeenUs = nowUs;
    }

    bool normalTracking =
        irSensorDataHealthy &&
        irCurrentSensorMask != 0x00 &&
        !wide &&
        (
            irLineState == IR_STATE_CENTERED ||
            irLineState == IR_STATE_LINE_LEFT ||
            irLineState == IR_STATE_LINE_RIGHT
        );

    if (normalTracking) {
        trackSeen = true;
        lastTrackUs = nowUs;
    }

    // ---- 3. Is the line fully lost right now? ----
    bool blind =
        irSensorDataHealthy &&
        irCalibrationValid &&
        irCurrentSensorMask == 0x00;

    if (!blind) {
        lossActive = false;
        lossAccepted = false;
        lossRejectReported = false;
        return;
    }

    // ---- 4. Decide ONCE, at the moment the loss starts ----
    if (!lossActive) {
        lossActive = true;
        lossStartUs = nowUs;

        bool recentJunction =
            junctionSeen &&
            (uint32_t)(nowUs - lastJunctionSeenUs) < DEAD_END_JUNCTION_MEMORY_US;

        bool trackedBeforeLoss =
            trackSeen &&
            (uint32_t)(nowUs - lastTrackUs) <= DEAD_END_TRACK_MEMORY_US;

        lossAccepted = trackedBeforeLoss && !recentJunction && !junctionContext;
        lossRejectReported = false;
    }

    // A junction context appearing mid-loss cancels the dead-end decision.
    if (junctionContext) {
        lossAccepted = false;
    }

    if (!lossAccepted) {
        if (!lossRejectReported) {
            lossRejectReported = true;
            Serial.println(F("LINE LOSS IGNORED (junction context)"));
        }
        return;
    }

    if ((uint32_t)(nowUs - lossStartUs) < DEAD_END_BLIND_LOSS_US) {
        return;
    }

    // ---- 5. Genuine dead end: force recovery ----
    lossActive = false;
    lossAccepted = false;
    junctionSeen = false;
    trackSeen = false;

    if (irActiveJunction.active) {
        releaseActiveJunctionLocally();   // from the junction watchdog paste
    }
    else {
        irPathEvent = IR_PATH_EVENT_NONE;
        irPathEventLatched = false;
        irPathCandidateRearmRequired = false;
        irPathExpiredCandidateMask = 0;
        irPathCandidateStartMask = 0;
        irPathCandidateStartedUs = 0;
    }

    irDeadEndRouteEventGuard = false;
    irDeadEndDetectionArmed = false;
    irDeadEndLineLossCount = 0;
    irDeadEndReacquireCount = 0;
        deadEndActiveBrake();
    irDeadEndRecoveryState = IR_DEAD_END_CONFIRMED;

    Serial.println(F("DEAD END FORCED"));
}
void verifyPIDImplementation() {
    Serial.println(F("=== PID VERIFY ==="));
    bool allPass = true;

    bool t1 = (fabsf((float)IR_SAMPLE_PERIOD_US * 1e-6f - 0.01f) < 1e-4f);
    Serial.print(F("T1 dt 10ms : ")); Serial.println(t1 ? F("PASS") : F("FAIL"));
    allPass &= t1;

    float vMaxWheel    = MOTOR_COMMAND_MAX_WHEEL_RADPS * wheelRadiusM;
    float yawAvailable = 2.0f * vMaxWheel / wheelTrackWidthM;
    bool  t2           = (yawAvailable >= PID_YAW_LIMIT_RADPS);
    Serial.print(F("T2 yaw cap : ")); Serial.println(t2 ? F("PASS") : F("FAIL"));
    allPass &= t2;

    int16_t  s_pos   = irLinePositionUm;
    float    s_trend = irPositionTrendUmPerSecond;
    uint16_t s_conf  = irCombinedConfidence;
    bool s_meas = irMeasurementValid, s_posV = irLinePositionValid,
         s_supp = irPositionSupportValid, s_amb = irPatternAmbiguous,
         s_health = irSensorDataHealthy, s_cal = irCalibrationValid;
    uint8_t  s_cols  = irActiveColumnCount;
    bool     s_armed = nanoMotorControlArmed;
    PIDLineFollowState s_state = pidLineFollow;

    irCombinedConfidence   = 1000;
    irMeasurementValid     = true;
    irLinePositionValid    = true;
    irPositionSupportValid = true;
    irPatternAmbiguous     = false;
    irSensorDataHealthy    = true;
    irCalibrationValid     = true;
    irActiveColumnCount    = 3;
    nanoMotorControlArmed  = true;

    pidLineFollow = PIDLineFollowState{};
    irLinePositionUm = 0; irPositionTrendUmPerSecond = 0;
    bool t3 = fabsf(computeLineFollowYawRate(micros() + 10000UL)) < 1e-4f;
    Serial.print(F("T3 zero    : ")); Serial.println(t3 ? F("PASS") : F("FAIL"));
    allPass &= t3;

    pidLineFollow = PIDLineFollowState{};
    irLinePositionUm = 5000; irPositionTrendUmPerSecond = 0;
    bool t4 = (computeLineFollowYawRate(micros() + 10000UL) < 0.0f);
    Serial.print(F("T4 +5mm    : ")); Serial.println(t4 ? F("PASS") : F("FAIL"));
    allPass &= t4;

    pidLineFollow = PIDLineFollowState{};
    irLinePositionUm = -5000; irPositionTrendUmPerSecond = 0;
    bool t5 = (computeLineFollowYawRate(micros() + 10000UL) > 0.0f);
    Serial.print(F("T5 -5mm    : ")); Serial.println(t5 ? F("PASS") : F("FAIL"));
    allPass &= t5;

    pidLineFollow = PIDLineFollowState{};
    irLinePositionUm = 30; irPositionTrendUmPerSecond = 0;
    bool t6 = fabsf(computeLineFollowYawRate(micros() + 10000UL)) < 1e-4f;
    Serial.print(F("T6 deadband: ")); Serial.println(t6 ? F("PASS") : F("FAIL"));
    allPass &= t6;

    pidLineFollow = PIDLineFollowState{};
    pidLineFollow.lastYawCmd = 1.0f;
    irMeasurementValid = false;
    float yGate = computeLineFollowYawRate(micros() + 10000UL);
    bool t7 = (yGate > 0.0f && yGate < 1.0f);
    Serial.print(F("T7 gate    : ")); Serial.println(t7 ? F("PASS") : F("FAIL"));
    allPass &= t7;

    irLinePositionUm = s_pos; irPositionTrendUmPerSecond = s_trend;
    irCombinedConfidence = s_conf; irMeasurementValid = s_meas;
    irLinePositionValid = s_posV; irPositionSupportValid = s_supp;
    irPatternAmbiguous = s_amb; irSensorDataHealthy = s_health;
    irCalibrationValid = s_cal; irActiveColumnCount = s_cols;
    nanoMotorControlArmed = s_armed;
    pidLineFollow = s_state;

    Serial.println(allPass ? F("=== ALL PASS ===") : F("=== FAILED ==="));
}

void setup() {
    Serial.begin(115200);
 initializeMotorDriver();
    loadIRCalibrationFromEEPROM();
    verifyPIDImplementation();
    lastIRSampleUs = micros();
    lastIRPrintUs = lastIRSampleUs;

    Serial.println(F("Meshmerize Nano IR firmware ready."));
    Serial.println(F("IR acquisition: 100 Hz"));
// ========================================
// INITIALIZE HARDWARE SPI SLAVE
// ========================================

// Hardware SS: D10
pinMode(10, INPUT_PULLUP);

// MOSI: D11
pinMode(11, INPUT);

// MISO: D12
pinMode(12, OUTPUT);

// SCK: D13
pinMode(13, INPUT);


// Enable SPI and SPI interrupt.
// Default configuration:
// Slave mode
// Mode 0
// MSB first

SPCR = _BV(SPE) | _BV(SPIE);

SPSR = 0;

// Idle byte preloaded for the first transfer
SPDR = 0x00;

// Pin-change interrupt on D10 (PB2 = PCINT2)
PCMSK0 |= _BV(PCINT2);
PCIFR  |= _BV(PCIF0);
PCICR  |= _BV(PCIE0);

sei();

Serial.println(F("Nano SPI slave initialized."));
}

// ========================================
// MOTION DEBUG (5 Hz) - set to false when finished
// ========================================
const bool NANO_MOTION_DEBUG_PRINT = true;

void printNanoMotionDebug() {
    if (!NANO_MOTION_DEBUG_PRINT) return;
    static uint32_t lastUs = 0;
    uint32_t now = micros();
    if ((uint32_t)(now - lastUs) < 200000UL) return;
    lastUs = now;

    Serial.print(F("DBG ls=")); Serial.print((uint8_t)irLineState);
    Serial.print(F(" m="));     Serial.print(irCurrentSensorMask, BIN);
    Serial.print(F(" pos="));   Serial.print(irLinePositionUm);
    Serial.print(F(" jA="));    Serial.print(irActiveJunction.active);
    Serial.print(F(" lc="));    Serial.print((uint8_t)irActiveJunction.lifecycle);
    Serial.print(F(" dir="));   Serial.print((uint8_t)irActiveJunction.selectedDirection);
    Serial.print(F(" pe="));    Serial.print(irPathEventLatched);
    Serial.print(F(" de="));    Serial.print((uint8_t)irDeadEndRecoveryState);
    Serial.print(F(" tf="));    Serial.print(nanoJunctionTurn.flags);
    Serial.print(F(" rem="));   Serial.print(nanoJunctionTurn.remainingTurnRad, 2);
    Serial.print(F(" v="));     Serial.print(nanoLineDecision.forwardSpeedMps, 3);
    Serial.print(F(" w="));     Serial.print(nanoLineDecision.desiredYawRateRadps, 2);
    Serial.print(F(" ok="));    Serial.print(nanoLineDecision.valid);
    Serial.print(F(" run="));   Serial.println(motorCommandRunning);
}

void loop() {

// ========================================
// A5 TELEMETRY / LEGACY COMMAND RECEPTION
// ========================================

processReceivedSPICommandFrame();


// ========================================
// A6 V3 ESTIMATOR RECEPTION
// ========================================

processReceivedMotionStateFrame();


// ========================================
// ESTIMATOR FRESHNESS
// ========================================

updateUnoMotionStateWatchdog();
updateNanoLocalMotorWatchdog();

// ========================================
// NANO-LOCAL JUNCTION TURN PROGRESS
// ========================================

updateNanoJunctionTurnProgress();
updateNanoDeadEndTurnProgress();
    handleIRCalibrationSerial();
     updateMotorBenchPulse();
     uint32_t nowUs = micros();

    if ((uint32_t)(nowUs - lastIRSampleUs) >=
        IR_SAMPLE_PERIOD_US) {

        lastIRSampleUs = nowUs;

  
        // ===============// ==========================================
// MAJOR 2 — COMPLETE IR PROCESSING CYCLE
// ==========================================

// 1. Acquire six raw sensor readings
acquireIRRaw();
// 2. Check raw sensor electrical health
updateIRSensorHealth();

// 2. Normalize using stored EEPROM calibration
bool normalizationValid = normalizeIRReadings();

// ==========================================
// CURRENT SIX-SENSOR ACTIVATION MASK
// ==========================================

irCurrentSensorMask = 0;

if (normalizationValid) {

    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        if (irNormalized[i] > IR_LINE_ACTIVE_THRESHOLD) {

            irCurrentSensorMask |= (1U << i);
        }
    }
}
// ==========================================
// DERIVE SPATIAL SENSOR EVIDENCE
// ==========================================

// IR1 and IR2: Left lateral
irLeftLateralEvidence =
    (irCurrentSensorMask & 0x03U) != 0;

// IR3: Front centre
irFrontCenterEvidence =
    (irCurrentSensorMask & 0x04U) != 0;

// IR4: Rear centre
irRearCenterEvidence =
    (irCurrentSensorMask & 0x08U) != 0;

// IR5 and IR6: Right lateral
irRightLateralEvidence =
    (irCurrentSensorMask & 0x30U) != 0;

if (normalizationValid) {

    estimateIRLinePosition();

}

else {

    // Invalidate all position estimates

    irLinePositionValid = false;

    irLinePositionUm = 0;

    irLineTotalWeight = 0;

    irLongitudinalBalanceUm = 0;

    irCenterPairDifference = 0;

    irCenterPairConfirmed = false;
}
// Calculate current signal-strength confidence
calculateIRSignalConfidence();
// Calculate spatial-consistency confidence
calculateIRSpatialConfidence();
detectIRPatternAmbiguity();
// Calculate IR3-IR4 consistency confidence
calculateIRCentralPairConfidence();
// Calculate IR3-IR4 consistency confidence
// 4. Prepare existing SPI packet
// (Still transmitting raw readings)
// Calculate combined calibration quality
calculateIRCalibrationConfidence();

// Calculate final IR confidence
calculateIRCombinedConfidence();
// ==========================================
// STEP 3 — UPDATE LINE STATE
// ==========================================
if (irDeadEndRecoveryState == IR_DEAD_END_IDLE) {
// Update path-event perception using the
// previous accepted line state and current mask.
updateIRJunctionCandidate(
    normalizationValid &&
    irCalibrationValid &&
    irSensorDataHealthy
);
finalizeIRJunctionClassification();
updateIRPathEvent(
    normalizationValid &&
    irCalibrationValid &&
    irSensorDataHealthy
);
updateIRJunctionAvailableExits();
updateIRJunctionType();
irJunctionSelectedDirection =
    selectIRJunctionDirection(irJunctionAvailableExits);
    captureConfirmedPathEventInJunctionMemory();
    static bool prevJunctionActive = false;
if (irActiveJunction.active && !prevJunctionActive) {
    Serial.print(F("JUNCTION LATCHED src="));
    Serial.print((uint8_t)irActiveJunction.source);   // 1=all-white pattern, 2=path event
    Serial.print(F(" mask=0x"));
    Serial.print(irCurrentSensorMask, HEX);
    Serial.print(F(" raw="));
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) { Serial.print(irRaw[i]); Serial.print(' '); }
    Serial.print(F(" cmdRunning="));
    Serial.println(motorCommandRunning);
}
prevJunctionActive = irActiveJunction.active;
    // ==========================================
// STORE LSRB DECISION IN JUNCTION MEMORY
// ==========================================

if (
    irActiveJunction.active &&
    irActiveJunction.lifecycle ==
        IR_JUNCTION_LIFECYCLE_CLASSIFIED &&
    irJunctionState ==
        IR_JUNCTION_STATE_DECISION_LATCHED &&
    irJunctionSelectedDirection !=
        IR_JUNCTION_EXIT_NONE
) {

    // Preserve the selected direction
    irActiveJunction.selectedDirection =
        irJunctionSelectedDirection;

    // Record decision timestamp
    irActiveJunction.decisionAtUs = micros();

    // Advance junction lifecycle
    irActiveJunction.lifecycle =
        IR_JUNCTION_LIFECYCLE_DECISION_READY;
}
// ========================================
// CAPTURE NANO-LOCAL JUNCTION REFERENCE
// ========================================

if (
    irActiveJunction.active &&
    irActiveJunction.lifecycle ==
        IR_JUNCTION_LIFECYCLE_DECISION_READY
) {

    captureNanoJunctionTurnReference();
}
} // End of normal junction/path-event processing
irLineState = classifyIRLineState();
// ========================================
// NANO-LOCAL OUTGOING-LINE ANCHORING
// ========================================

updateNanoJunctionOutgoingAnchoring(
    normalizationValid &&
    irCalibrationValid &&
    irSensorDataHealthy
);
updateIRDeadEndDetection(
    normalizationValid &&
    irCalibrationValid &&
    irSensorDataHealthy
);
updateIRDeadEndReacquisition(
    normalizationValid &&
    irCalibrationValid &&
    irSensorDataHealthy
);
// Store latest perception state in rolling history
storeIRHistory();
// Calculate historical line-position trend
updateIRPositionTrend();
// ==========================================
// STEP 4 — AUTOMATIC LINE HISTORY RETRIEVAL
// ==========================================

// Retrieve historical guidance only when
// the current IR measurement is invalid.

if (!irMeasurementValid) {

    retrieveLastValidIRObservation();

}
else {

    // Current measurement is valid.
    // Historical recovery information is unnecessary.

    irHistoryValidAvailable = false;
}
// New ambiguity detection
updateDeadEndWatchdog();
updateJunctionTimeoutWatchdog();
updateNanoAutomaticMotorArming();
updateNanoLocalMotorController();
printNanoMotionDebug();
prepareIRTransmissionPacket();


// 5. Mark acquisition cycle complete

irSampleAvailable = true;
#if 0  // Disable verbose diagnostics during SPI operation
// ==========================================
// STEP 4 — LINE POSITION DIAGNOSTICS
// ==========================================

// Print at the existing 10 Hz diagnostic rate

if ((uint32_t)(nowUs - lastIRPrintUs) >=
    IR_PRINT_PERIOD_US) {

    lastIRPrintUs = nowUs;

    Serial.println(F("===== IR POSITION ESTIMATION ====="));

    Serial.print(F("Position (um): "));
    Serial.println(irLinePositionUm);

    Serial.print(F("Longitudinal Balance (um): "));
    Serial.println(irLongitudinalBalanceUm);

    Serial.print(F("Total Weight: "));
    Serial.println(irLineTotalWeight);
// ==========================================
// SIGNAL-STRENGTH CONFIDENCE DIAGNOSTICS
// ==========================================

Serial.print(F("Signal Confidence: "));
Serial.print(irSignalConfidence);
Serial.println(F("/1000"));

Serial.print(F("Active Sensor Count: "));
Serial.print(irActiveSensorCount);
Serial.print(F("Spatial Confidence: "));
Serial.print(irSpatialConfidence);
Serial.println(F("/1000"));

Serial.print(F("Active Columns: "));
Serial.print(irActiveColumnCount);
Serial.println(F("/5"));
Serial.print(F("Position Support Valid: "));
Serial.println(
    irPositionSupportValid ? F("YES") : F("NO")
);
Serial.print(F("Active Clusters: "));
Serial.println(irActiveClusterCount);
Serial.println(F("/6"));
    Serial.print(F("Central Pair Confirmed: "));
    Serial.println(irCenterPairConfirmed ? F("YES") : F("NO"));
Serial.print(F("Central Pair Confidence: "));
Serial.print(F("Pattern Ambiguous: "));
Serial.println(
    irPatternAmbiguous ? F("YES") : F("NO")
);

Serial.print(F("Measurement Valid: "));
Serial.println(
    irMeasurementValid ? F("YES") : F("NO")
);
// ==========================================
// STEP 7 — FINAL CONFIDENCE DIAGNOSTICS
// ==========================================

Serial.println(F("===== FINAL IR CONFIDENCE ====="));

Serial.print(F("Calibration Confidence: "));
Serial.print(irCalibrationConfidence);
Serial.println(F("/1000"));

Serial.print(F("Signal Confidence: "));
Serial.print(irSignalConfidence);
Serial.println(F("/1000"));

Serial.print(F("Spatial Confidence: "));
Serial.print(irSpatialConfidence);
Serial.println(F("/1000"));

Serial.print(F("Central Pair Confidence: "));

if (irCentralPairConfidenceValid) {
    Serial.print(irCentralPairConfidence);
    Serial.println(F("/1000"));
}
else {
    Serial.println(F("N/A"));
}

Serial.print(F("Combined IR Confidence: "));
Serial.print(irCombinedConfidence);
Serial.println(F("/1000"));

Serial.print(F("Pattern Ambiguous: "));
Serial.println(
    irPatternAmbiguous ? F("YES") : F("NO")
);

Serial.print(F("Measurement Valid: "));
Serial.println(
    irMeasurementValid ? F("YES") : F("NO")
);

Serial.println(F("=============================="));
if (irCentralPairConfidenceValid) {

    Serial.print(irCentralPairConfidence);
    Serial.println(F("/1000"));
}
else {

    Serial.println(F("N/A"));
}
    Serial.print(F("IR3 - IR4 Difference: "));
    Serial.println(irCenterPairDifference);

    Serial.print(F("Position Valid: "));
    Serial.println(irLinePositionValid ? F("YES") : F("NO"));

    Serial.println(F("=================================="));
    Serial.print(F("Calibration Confidence: "));
Serial.println(irCalibrationConfidence);

Serial.print(F("Signal Confidence: "));
Serial.println(irSignalConfidence);

Serial.print(F("Spatial Confidence: "));
Serial.println(irSpatialConfidence);

Serial.print(F("Central Pair Confidence: "));

if (irCentralPairConfidenceValid) {
    Serial.println(irCentralPairConfidence);
}
else {
    Serial.println(F("N/A"));
}

Serial.print(F("COMBINED IR CONFIDENCE: "));
Serial.print(irCombinedConfidence);
Serial.println(F("/1000"));

Serial.print(F("MEASUREMENT VALID: "));
Serial.println(irMeasurementValid ? F("YES") : F("NO"));
// ==========================================
// LINE STATE DIAGNOSTICS
// ==========================================

Serial.print(F("LINE STATE: "));


switch (irLineState) {
    case IR_STATE_SENSOR_FAULT:
    Serial.println(F("SENSOR FAULT"));
        break;
    case IR_STATE_CALIBRATION_INVALID:
        Serial.println(F("CALIBRATION INVALID"));
        break;

    case IR_STATE_LINE_LOST:
        Serial.println(F("LINE LOST"));
        break;

    case IR_STATE_INSUFFICIENT_SUPPORT:
        Serial.println(F("INSUFFICIENT SUPPORT"));
        break;

    case IR_STATE_AMBIGUOUS:
        Serial.println(F("AMBIGUOUS PATTERN"));
        break;

    case IR_STATE_POSITION_INVALID:
        Serial.println(F("POSITION INVALID"));
        break;

    case IR_STATE_CENTERED:
        Serial.println(F("CENTERED"));
        break;

    case IR_STATE_LINE_LEFT:
        Serial.println(F("LINE LEFT"));
        break;

    case IR_STATE_LINE_RIGHT:
        Serial.println(F("LINE RIGHT"));
        break;

    case IR_STATE_LINE_LOSS_PENDING:
    Serial.println(F("LINE LOSS PENDING"));
        break;
    default:
        Serial.println(F("UNKNOWN"));
        break;
}
// ==========================================
// DEAD-END RECOVERY DIAGNOSTICS
// ==========================================

Serial.println(F("===== DEAD-END RECOVERY ====="));

Serial.print(F("Recovery State: "));

switch (irDeadEndRecoveryState) {

    case IR_DEAD_END_IDLE:
        Serial.println(F("IDLE"));
        break;

    case IR_DEAD_END_CONFIRMED:
        Serial.println(F("DEAD END CONFIRMED"));
        break;

    case IR_DEAD_END_REVERSE_SEARCH:
        Serial.println(F("REVERSE SEARCH"));
        break;

    case IR_DEAD_END_LINE_REACQUIRED:
        Serial.println(F("LINE REACQUIRED"));
        break;

    case IR_DEAD_END_U_TURN:
        Serial.println(F("U-TURN"));
        break;

    case IR_DEAD_END_COMPLETE:
        Serial.println(F("COMPLETE"));
        break;

    default:
        Serial.println(F("UNKNOWN"));
        break;
}

Serial.print(F("Detection Armed: "));
Serial.println(
    irDeadEndDetectionArmed ? F("YES") : F("NO")
);

Serial.print(F("Dead-End Loss Count: "));
Serial.println(irDeadEndLineLossCount);

Serial.print(F("Reacquisition Count: "));
Serial.println(irDeadEndReacquireCount);

Serial.println(F("=============================="));
// ==========================================
// RAW AND NORMALIZED SENSOR READINGS
// ==========================================

Serial.println(F("===== RAW / NORMALIZED ====="));

for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

    Serial.print(F("IR"));
    Serial.print(i + 1);

    Serial.print(F(" | RAW: "));
    Serial.print(irRaw[i]);

    Serial.print(F(" | NORMALIZED: "));
    Serial.println(irNormalized[i]);
}

Serial.println(F("============================"));
// ==========================================
// HISTORICAL POSITION TREND DIAGNOSTICS
// ==========================================

Serial.println(F("===== POSITION TREND ====="));

Serial.print(F("Trend Valid: "));
Serial.println(
    irPositionTrendValid ? F("YES") : F("NO")
);

Serial.print(F("Valid Trend Samples: "));
Serial.print(irPositionTrendSampleCount);
Serial.print(F("/"));
Serial.println(IR_TREND_WINDOW_SAMPLES);

if (irPositionTrendValid) {

    Serial.print(F("Position Trend: "));
    Serial.print(
        irPositionTrendUmPerSecond / 1000.0f,
        3
    );
    Serial.println(F(" mm/s"));

    if (irPositionTrendUmPerSecond > 0.0f) {
        Serial.println(F("Trend Direction: TOWARDS IR6"));
    }

    else if (irPositionTrendUmPerSecond < 0.0f) {
        Serial.println(F("Trend Direction: TOWARDS IR1"));
    }

    else {
        Serial.println(F("Trend Direction: STABLE"));
    }
}

else {
    Serial.println(F("Trend unavailable: insufficient observations"));
}
// ==========================================
// PATH EVENT STATE DIAGNOSTICS
// ==========================================

Serial.println(F("===== PATH EVENT STATUS ====="));
// ===== JUNCTION DECISION STATUS =====

Serial.println(F("===== JUNCTION DECISION ====="));

Serial.print(F("Junction Type: "));

switch (irJunctionType) {
    case IR_JUNCTION_NONE:
        Serial.println(F("NONE"));
        break;

    case IR_JUNCTION_CORNER:
        Serial.println(F("CORNER"));
        break;

    case IR_JUNCTION_T:
        Serial.println(F("T-JUNCTION"));
        break;

    case IR_JUNCTION_CROSS:
        Serial.println(F("CROSS"));
        break;

    default:
        Serial.println(F("UNKNOWN"));
        break;
}

// ==========================================
// JUNCTION STATE MACHINE DIAGNOSTICS
// ==========================================

Serial.print(F("Junction State: "));

switch (irJunctionState) {

    case IR_JUNCTION_STATE_NONE:
        Serial.println(F("NONE"));
        break;

    case IR_JUNCTION_STATE_CANDIDATE:
        Serial.println(F("CANDIDATE"));
        break;

    case IR_JUNCTION_STATE_OVERRUN:
        Serial.println(F("OVERRUN"));
        break;

    case IR_JUNCTION_STATE_T_CONFIRMED:
        Serial.println(F("T CONFIRMED"));
        break;

    case IR_JUNCTION_STATE_CROSS_CONFIRMED:
        Serial.println(F("CROSS CONFIRMED"));
        break;

    case IR_JUNCTION_STATE_DECISION_LATCHED:
        Serial.println(F("DECISION LATCHED"));
        break;

    default:
        Serial.println(F("UNKNOWN"));
        break;
}

// ==========================================
// ACTIVE JUNCTION MEMORY DIAGNOSTICS
// ==========================================

Serial.println(F("===== ACTIVE JUNCTION MEMORY ====="));

Serial.print(F("Record Active: "));
Serial.println(irActiveJunction.active ? F("YES") : F("NO"));

if (irActiveJunction.active) {

    Serial.print(F("Junction ID: "));
    Serial.println(irActiveJunction.junctionId);

    Serial.print(F("Record Source: "));
    Serial.println((uint8_t)irActiveJunction.source);

    Serial.print(F("Path Event: "));
    Serial.println((uint8_t)irActiveJunction.pathEvent);

    Serial.print(F("Stored Junction Type: "));
    Serial.println((uint8_t)irActiveJunction.junctionType);

    Serial.print(F("Stored Entry Mask: 0x"));
    Serial.println(irActiveJunction.entryMask, HEX);

    Serial.print(F("Stored Capture Mask: 0x"));
    Serial.println(irActiveJunction.captureMask, HEX);

    Serial.print(F("Stored Available Exits: 0x"));
    Serial.println(irActiveJunction.availableExits, HEX);

    Serial.print(F("Stored Selected Direction: "));
    Serial.println((uint8_t)irActiveJunction.selectedDirection);

    Serial.print(F("Lifecycle: "));
    Serial.println((uint8_t)irActiveJunction.lifecycle);

    Serial.print(F("Recovery Required: "));
    Serial.println(irActiveJunction.recoveryRequired ? F("YES") : F("NO"));

    Serial.print(F("Turn Command Sent: "));
    Serial.println(irActiveJunction.turnCommandSent ? F("YES") : F("NO"));

    Serial.print(F("Turn Execution Complete: "));
    Serial.println(irActiveJunction.turnExecutionComplete ? F("YES") : F("NO"));

    Serial.print(F("Completion Acknowledged: "));
    Serial.println(irActiveJunction.completionAcknowledged ? F("YES") : F("NO"));
}

Serial.println(F("=================================="));
Serial.print(F("Junction Candidate Count: "));
Serial.println(irJunctionCandidateCount);

Serial.print(F("Junction Line Loss Count: "));
Serial.println(irJunctionLineLossCount);

Serial.print(F("Junction Straight Reacquire Count: "));
Serial.println(irJunctionStraightReacquireCount);

Serial.print(F("Junction Capture Mask: 0x"));
Serial.println(irJunctionCaptureMask, HEX);

Serial.print(F("Junction Entry Mask: 0x"));
Serial.println(irJunctionEntryMask, HEX);
Serial.print(F("Available Exits: 0x"));
Serial.println(irJunctionAvailableExits, HEX);

Serial.print(F("Selected Direction: "));

switch (irJunctionSelectedDirection) {
    case IR_JUNCTION_EXIT_LEFT:
        Serial.println(F("LEFT"));
        break;

    case IR_JUNCTION_EXIT_STRAIGHT:
        Serial.println(F("STRAIGHT"));
        break;

    case IR_JUNCTION_EXIT_RIGHT:
        Serial.println(F("RIGHT"));
        break;

    default:
        Serial.println(F("NONE"));
        break;
}

Serial.println(F("=============================="));
Serial.print(F("Current Event: "));

switch (irPathEvent) {

    case IR_PATH_EVENT_NONE:
        Serial.println(F("NONE"));
        break;

    case IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE:
        Serial.println(F("STRAIGHT + RIGHT CANDIDATE"));
        break;

    case IR_PATH_EVENT_RIGHT_TURN_CONFIRMED:
        Serial.println(F("RIGHT TURN CONFIRMED"));
        break;
    case IR_PATH_EVENT_STRAIGHT_RIGHT_CONFIRMED:
    Serial.println(F("STRAIGHT + RIGHT CONFIRMED"));
    break;
    case IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE:
        Serial.println(F("LEFT CANDIDATE"));
        break;

    case IR_PATH_EVENT_LEFT_AVAILABLE_CONFIRMED:
        Serial.println(F("LEFT TURN CONFIRMED"));
        break;

    default:
        Serial.println(F("UNKNOWN"));
        break;
}

Serial.print(F("Current Mask: 0x"));
Serial.println(irCurrentSensorMask, HEX);

Serial.print(F("Previous Mask: 0x"));
Serial.println(irPreviousSensorMask, HEX);

Serial.print(F("Candidate Start Mask: 0x"));
Serial.println(irPathCandidateStartMask, HEX);
// Candidate timeout status
Serial.print(F("Candidate Timed Out: "));
Serial.println(
    irPathCandidateTimedOut ? F("YES") : F("NO")
);

// Candidate re-arming status
Serial.print(F("Candidate Rearm Required: "));
Serial.println(
    irPathCandidateRearmRequired ? F("YES") : F("NO")
);

// Previously expired candidate
Serial.print(F("Expired Candidate Mask: 0x"));
Serial.println(irPathExpiredCandidateMask, HEX);
Serial.print(F("Event Capture Mask: 0x"));
Serial.println(irPathEventCaptureMask, HEX);

Serial.print(F("Event Latched: "));
Serial.println(irPathEventLatched ? F("YES") : F("NO"));

Serial.print(F("Previous Mask Valid: "));
Serial.println(
    irPreviousSensorMaskValid ? F("YES") : F("NO")
);

if (irPathEvent == IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE ||
    irPathEvent == IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE) {

    Serial.print(F("Candidate Age (ms): "));

    Serial.println(
        (uint32_t)(micros() - irPathCandidateStartedUs) / 1000UL
    );
}

else if (irPathEventLatched) {

    Serial.print(F("Event Age (ms): "));

    Serial.println(
        (uint32_t)(micros() - irPathEventTimestampUs) / 1000UL
    );
}

Serial.println(F("=============================="));
Serial.println(F("=========================="));
}
Serial.print(F("SENSOR DATA HEALTH: "));
Serial.println(
    irSensorDataHealthy ? F("HEALTHY") : F("FAULT")
);

Serial.print(F("SENSOR FAULT MASK: "));
Serial.println(irSensorFaultMask, BIN);
// ==========================================
// STEP 6 — STATE TRANSITION DIAGNOSTICS
// ==========================================

Serial.println(F("===== STATE TRANSITION ====="));

Serial.print(F("Current State ID: "));
Serial.println((uint8_t)irLineState);

Serial.print(F("Candidate State ID: "));
Serial.println((uint8_t)irCandidateLineState);

Serial.print(F("Confirmation Progress: "));
Serial.print(irCandidateStateCount);
Serial.print('/');
Serial.println(IR_STATE_CONFIRM_SAMPLES);

Serial.print(F("Enter Threshold (um): "));
Serial.println(IR_POSITION_ENTER_THRESHOLD_UM);

Serial.print(F("Exit Threshold (um): "));
Serial.println(IR_POSITION_EXIT_THRESHOLD_UM);

Serial.println(F("============================"));// ==========================================
// TEMPORAL MEMORY DIAGNOSTICS
// ==========================================

Serial.println(F("===== IR HISTORY ====="));

Serial.print(F("History Entries: "));
Serial.println(irHistoryCount);

Serial.print(F("History Write Index: "));
Serial.println(irHistoryWriteIndex);

if (!irMeasurementValid) {

    if (irHistoryValidAvailable) {

        Serial.println(F("PREVIOUS VALID OBSERVATION FOUND"));

        Serial.print(F("Previous Position (um): "));
        Serial.println(irHistoryLastValidPositionUm);

        Serial.print(F("Previous State ID: "));
        Serial.println((uint8_t)irHistoryLastValidState);

        Serial.print(F("Previous Confidence: "));
        Serial.println(irHistoryLastValidConfidence);

        Serial.print(F("Observation Age (ms): "));
        Serial.println(irHistoryLastValidAgeMs);
    }

    else {

        Serial.println(F("NO VALID HISTORY AVAILABLE"));
    }
}

else {

    Serial.println(F("CURRENT IR MEASUREMENT VALID"));
}

Serial.println(F("======================"));
Serial.print(F("CONSECUTIVE LINE LOSS: "));
Serial.print(irConsecutiveLineLossCount);
Serial.print(F("/"));
Serial.println(IR_LINE_LOSS_CONFIRM_SAMPLES);
// ==========================================
// STEP 6 — DUAL-LAYER MEMORY DIAGNOSTICS
// ==========================================

Serial.println(F("===== TEMPORAL MEMORY ====="));

// Layer 1: Circular history
Serial.print(F("History Entries: "));
Serial.println(irHistoryCount);

Serial.print(F("Write Index: "));
Serial.println(irHistoryWriteIndex);


// Layer 2: Persistent last valid observation
Serial.print(F("Last Valid Stored: "));
Serial.println(
    irLastValidObservationStored ? F("YES") : F("NO")
);

if (irHistoryValidAvailable) {

    Serial.print(F("Previous Position (um): "));
    Serial.println(irHistoryLastValidPositionUm);

    Serial.print(F("Previous State ID: "));
    Serial.println((uint8_t)irHistoryLastValidState);

    Serial.print(F("Original Confidence: "));
    Serial.println(irHistoryOriginalConfidence);

    Serial.print(F("Recovery Confidence: "));
    Serial.println(irHistoryLastValidConfidence);

    Serial.print(F("Observation Age (ms): "));
    Serial.println(irHistoryLastValidAgeMs);

    Serial.print(F("Observation Fresh: "));
    Serial.println(
        irHistoryObservationFresh ? F("YES") : F("NO")
    );
}

else if (!irMeasurementValid) {

    Serial.println(F("NO VALID HISTORICAL OBSERVATION"));
}

else {

    Serial.println(F("CURRENT MEASUREMENT VALID"));
}

Serial.println(F("==========================="));
//   =========================
// IR NORMALISATION DIAGNOSTICS
// ========================================

if ((uint32_t)(nowUs - lastIRPrintUs) >=
    IR_PRINT_PERIOD_US) {

    lastIRPrintUs = nowUs;

    if (irCalibrationValid) {

        Serial.print(F("RAW/NORMALIZED: "));

        for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

            Serial.print(F("S"));
            Serial.print(i + 1);

            Serial.print('=');
            Serial.print(irRaw[i]);

            Serial.print('/');
            Serial.print(irNormalized[i]);

            Serial.print(F("  "));
        }

        Serial.println();
    }

    else {

        Serial.println(
            F("NORMALIZATION INVALID: CHECK EEPROM CALIBRATION")
        );
    }
}
#endif
}

#if SPI_DEBUG
    static uint32_t dbgT = 0;

    if (millis() - dbgT > 500) {

        dbgT = millis();

        Serial.print(F("ISR count: "));
        Serial.print(spiIsrCount);
        Serial.print(F(" SS: "));
        Serial.println(digitalRead(10));
    }
#endif
}