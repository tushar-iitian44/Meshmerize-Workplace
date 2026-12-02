#include <EEPROM.h>
#include <stdint.h>
#include <avr/interrupt.h>

// Set to 1 only for debugging. Serial prints create interrupts that can
// delay the SPI ISR, so keep it 0 when the Uno runs at 1 MHz.
#define SPI_DEBUG 0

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
// ========================================
// TEMPORARY IR DATA TRANSMISSION
// ========================================

// Total packet size:
// Header (1) + Sequence (1)
// + Six sensors (12) + Checksum (1)

const uint8_t SPI_IR_PACKET_SIZE = 15;

const uint8_t SPI_IR_PACKET_HEADER = 0x5A;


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
const uint32_t IR_PATH_CANDIDATE_TIMEOUT_US = 10000000UL;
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
// MAJOR 2.7 — PATH EVENT TRANSITION
// CANDIDATE DETECTION AND CONFIRMATION
// ==========================================

// ==========================================
// MAJOR 2.7 — PATH EVENT TRANSITION
// CANDIDATE PRESERVATION AND CONFIRMATION
// ==========================================

void updateIRPathEvent(bool sampleHealthy) {

    // Do not overwrite an already confirmed event
    if (irPathEventLatched) {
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
        // Previous accepted state: CENTERED
        // Current pattern: W,W,W,W,W,B

        if (irLineState == IR_STATE_CENTERED &&
            currentMask == IR_MASK_LEFT_CANDIDATE) {

            irPathEvent =
                IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE;

            irPathCandidateEntryLineState =
                irLineState;

            irPathCandidateStartMask =
                currentMask;

            irPathCandidateStartedUs =
                currentTimeUs;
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
        }
    }

    // ======================================
    // 4. CONFIRM LEFT TURN
    // ======================================

    if (irPathEvent ==
        IR_PATH_EVENT_LEFT_AVAILABLE_CANDIDATE) {

        if (currentMask == IR_MASK_TURN_CONFIRM) {

            irPathEvent =
                IR_PATH_EVENT_LEFT_AVAILABLE_CONFIRMED;

            irPathEventLatched = true;

            irPathEventCaptureMask = currentMask;

            irPathEventTimestampUs = currentTimeUs;
        }

        // IMPORTANT:
        // Other intermediate masks do not cancel
        // the candidate. Timeout handles cancellation.
    }

    // ======================================
    // 5. CONFIRM RIGHT TURN
    // ======================================

   // ======================================
// 5. RESOLVE STRAIGHT + RIGHT CANDIDATE
// ======================================

else if (
    irPathEvent ==
    IR_PATH_EVENT_STRAIGHT_RIGHT_CANDIDATE
) {

    // Outcome A: Right-turn confirmation
    if (currentMask == IR_MASK_TURN_CONFIRM) {

        irPathEvent =
            IR_PATH_EVENT_RIGHT_TURN_CONFIRMED;

        irPathEventLatched = true;

        irPathEventCaptureMask = currentMask;

        irPathEventTimestampUs = currentTimeUs;

        irStraightRightCenteredCount = 0;
    }

    // Outcome B: Straight path reacquired
    else if (currentMask == IR_MASK_CENTERED) {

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
    }
}
    // ======================================
    // 6. UPDATE PREVIOUS SENSOR MASK
    // ======================================

    irPreviousSensorMask = currentMask;

    irPreviousSensorMaskValid = true;
}
void updateIRJunctionAvailableExits() {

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
              IR_JUNCTION_EXIT_STRAIGHT):

        case (IR_JUNCTION_EXIT_STRAIGHT |
              IR_JUNCTION_EXIT_RIGHT):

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

void prepareIRTransmissionPacket() {

    // Select the buffer not currently published
    uint8_t buildBuffer = spiActiveBuffer ^ 1;

    // Check whether this buffer is being transmitted
    uint8_t savedSREG = SREG;
    cli();

    bool bufferBusy =
        spiSendingPacket &&
        (spiSendingBufferIndex == buildBuffer);

    SREG = savedSREG;

    // Do not overwrite a buffer being transmitted
    if (bufferBusy) {
        return;
    }

    // BYTE 0: Packet header
    spiIrTxBuffer[buildBuffer][0] =
        SPI_IR_PACKET_HEADER;

    // BYTE 1: Sequence number
    spiIrTxBuffer[buildBuffer][1] =
        spiSequence;

    // BYTES 2–13: Six sensor readings
    for (uint8_t i = 0; i < IR_SENSOR_COUNT; i++) {

        uint16_t reading = irRaw[i];

        // Low byte
        spiIrTxBuffer[buildBuffer][2 + (2 * i)] =
            reading & 0xFF;

        // High byte
        spiIrTxBuffer[buildBuffer][3 + (2 * i)] =
            (reading >> 8) & 0xFF;
    }

    // BYTE 14: XOR checksum
    uint8_t checksum = 0;

    for (uint8_t i = 0; i < SPI_IR_PACKET_SIZE - 1; i++) {

        checksum ^= spiIrTxBuffer[buildBuffer][i];
    }

    spiIrTxBuffer[buildBuffer][14] = checksum;

    // Increment sequence for next packet
    spiSequence++;

    // Publish the completed packet atomically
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

ISR(SPI_STC_vect) {

#if SPI_DEBUG
    spiIsrCount++;
#endif

    // ====================================
    // CONTINUE TRANSMITTING IR PACKET
    // ====================================

    if (spiSendingPacket) {

        uint8_t index = spiTxIndex;

        if (index < SPI_IR_PACKET_SIZE) {

            uint8_t buffer = spiSendingBufferIndex;

            SPDR = spiIrTxBuffer[buffer][index];

            spiTxIndex = index + 1;
        }

        else {

            // Transmission completed
            spiSendingPacket = false;

            spiTxIndex = 0;

            SPDR = 0x00;
        }
    }

    // ====================================
    // WAIT FOR UNO REQUEST
    // ====================================

    else {

        uint8_t receivedByte = SPDR;

        if (receivedByte == SPI_REQUEST_BYTE) {

            // Lock onto the currently published buffer
            uint8_t buffer = spiActiveBuffer;

            spiSendingBufferIndex = buffer;

            // Load first packet byte
            SPDR = spiIrTxBuffer[buffer][0];

            spiTxIndex = 1;

            spiSendingPacket = true;
        }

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

ISR(PCINT0_vect) {

    spiSendingPacket = false;
    spiTxIndex = 0;

    if (PINB & _BV(PINB2)) {

        // SS HIGH: transaction finished
        TIMSK0 |= _BV(TOIE0);
    }

    else {

        // SS LOW: transaction starting
        TIMSK0 &= ~_BV(TOIE0);
    }
}

void setup() {
    Serial.begin(115200);

    loadIRCalibrationFromEEPROM();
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

void loop() {
    handleIRCalibrationSerial();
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
// ==========================================
// DERIVE SPATIAL SENSOR EVIDENCE
// ==========================================

// IR1 and IR2: Left side
irLeftLateralEvidence =
    (irCurrentSensorMask & 0x03U) != 0;

// IR3: Front centre
irFrontCenterEvidence =
    (irCurrentSensorMask & 0x04U) != 0;

// IR4: Rear centre
irRearCenterEvidence =
    (irCurrentSensorMask & 0x08U) != 0;

// IR5 and IR6: Right side
irRightLateralEvidence =
    (irCurrentSensorMask & 0x30U) != 0;
// 3. Calculate line position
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
// Update path-event perception using the
// previous accepted line state and current mask.

updateIRPathEvent(
    normalizationValid &&
    irCalibrationValid &&
    irSensorDataHealthy
);
updateIRJunctionAvailableExits();
updateIRJunctionType();
irJunctionSelectedDirection =
    selectIRJunctionDirection(irJunctionAvailableExits);
irLineState = classifyIRLineState();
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

prepareIRTransmissionPacket();


// 5. Mark acquisition cycle complete
irSampleAvailable = true;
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
