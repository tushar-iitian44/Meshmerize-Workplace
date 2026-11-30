#include <SPI.h>

// ========================================
// MESHMERIZE — UNO SPI MASTER TEST
// ========================================

const uint8_t NANO_CS_PIN = A0;

// TB6612FNG standby
const uint8_t MOTOR_STBY_PIN = 4;

// Expected packet from Nano
const uint8_t EXPECTED_PACKET[6] = {
    0xA5,
    0x5A,
    0x01,
    0xC3,
    0x3C,
    0x7E
};

const uint8_t PACKET_SIZE = 6;


// ========================================
// SETUP
// ========================================

void setup() {

    Serial.begin(115200);

    // Keep motor driver disabled
    pinMode(MOTOR_STBY_PIN, OUTPUT);
    digitalWrite(MOTOR_STBY_PIN, LOW);

    // D10 must remain OUTPUT for SPI master mode.
    // It is also connected to TB6612 BIN2.
    pinMode(10, OUTPUT);

    // Our actual Nano Chip Select is A0.
    pinMode(NANO_CS_PIN, OUTPUT);
    digitalWrite(NANO_CS_PIN, HIGH);

    // Initialize hardware SPI
    SPI.begin();

    Serial.println();
    Serial.println(F("=============================="));
    Serial.println(F("MESHMERIZE UNO SPI MASTER TEST"));
    Serial.println(F("=============================="));

    Serial.println(F("SPI clock: 1 MHz"));
    Serial.println(F("SPI mode: 0"));
    Serial.println(F("Chip Select: A0"));
}


void loop() {

    uint8_t received[PACKET_SIZE] = {};

    bool packetValid = true;

    SPI.beginTransaction(
        SPISettings(
            1000000,
            MSBFIRST,
            SPI_MODE0
        )
    );

    // Select Nano
    digitalWrite(NANO_CS_PIN, LOW);

    delayMicroseconds(2);

    // STEP 1: Send request byte
    // Nano recognizes 0xA5 and prepares its response.
    uint8_t commandResponse = SPI.transfer(0xA5);

    (void)commandResponse;

    // Give Nano's SPI interrupt time to load
    // the first response byte into SPDR.
    delayMicroseconds(10);

    // STEP 2: Receive six response bytes
    for (uint8_t i = 0; i < PACKET_SIZE; i++) {

        received[i] = SPI.transfer(0x00);
    }

    // Deselect Nano
    digitalWrite(NANO_CS_PIN, HIGH);

    SPI.endTransaction();


    // ========================================
    // VERIFY RECEIVED PACKET
    // ========================================

    for (uint8_t i = 0; i < PACKET_SIZE; i++) {

        if (received[i] != EXPECTED_PACKET[i]) {

            packetValid = false;
            break;
        }
    }


    // ========================================
    // SERIAL DIAGNOSTICS
    // ========================================

    Serial.print(F("Received: "));

    for (uint8_t i = 0; i < PACKET_SIZE; i++) {

        if (received[i] < 0x10) {
            Serial.print('0');
        }

        Serial.print(received[i], HEX);
        Serial.print(' ');
    }

    Serial.println();

    if (packetValid) {

        Serial.println(F("SPI PACKET: PASS"));
    }

    else {

        Serial.println(F("SPI PACKET: FAIL"));
    }

    Serial.println(F("------------------------------"));

    delay(500);
}
