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

// Packet sequence counter
uint8_t spiSequence = 0;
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

        acquireIRRaw();
        normalizeIRReadings();
 prepareIRTransmissionPacket();
        irSampleAvailable = true;
        // ========================================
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
