/*
  RadioLib LR2021 Extended Ranging & Radial Doppler Velocity Example

  Demonstrates:
  1. Two-Way Time-of-Flight (TW-ToA) ranging between two Semtech LR2021 modules.
  2. Obtaining Doppler-compensated distance and radial relative velocity (m/s)
     using the RangingResultExtended_t structure.
  3. Signal quality metrics (RSSI, SNR, raw ToF counts).

  Author: UT2UH @ Vectronis TActical
*/

#include <RadioLib.h>

// Pinout definitions (adjust for your hardware board):
#define LR_NSS_PIN   10
#define LR_DIO5_PIN  2
#define LR_NRST_PIN  3
#define LR_BUSY_PIN  9

LR2021 radio = new Module(LR_NSS_PIN, LR_DIO5_PIN, LR_NRST_PIN, LR_BUSY_PIN);

// Role selector: true for Master (Initiator), false for Slave (Ground Anchor)
const bool isMaster = true;
const uint32_t rangingAddress = 0x12345678;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  Serial.println(F("\n=== RadioLib LR2021 Extended Ranging & Doppler Velocity ==="));

  ConfigLoRa_t config;
  config.frequency = 2400.0;
  config.bandwidth = 1625.0; // 1.625 MHz for high-precision ToF
  config.spreadingFactor = 7;
  config.codingRate = 5;
  config.power = 13;

  int state = radio.begin(config);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("[ERROR] LR2021 initialization failed: %d\n", state);
    while (true) delay(1000);
  }
  Serial.println(F("[LR2021] Modem initialized at 2.4 GHz ISM."));

  if (isMaster) {
    Serial.println(F("[ROLE] Configured as MASTER (Ranging Initiator)."));
  } else {
    Serial.println(F("[ROLE] Configured as SLAVE (Anchor Responder)."));
    state = radio.startRanging(false, rangingAddress);
    if (state != RADIOLIB_ERR_NONE) {
      Serial.printf("[ERROR] Slave startRanging failed: %d\n", state);
    }
  }
}

void loop() {
  if (isMaster) {
    Serial.print(F("[LR2021] Initiating ranging ping ... "));
    int state = radio.range(true, rangingAddress);

    if (state == RADIOLIB_ERR_NONE) {
      LR2021::RangingResultExtended_t res;
      if (radio.getRangingResultExtended(res) == RADIOLIB_ERR_NONE && res.valid) {
        Serial.println(F("SUCCESS!"));
        Serial.printf("  Distance: %.2f m | Radial Velocity: %+.2f m/s\n", res.distance, res.velocity);
        Serial.printf("  RSSI:     %.1f dBm | SNR: %+.1f dB | Raw ToF: [%u, %u]\n", 
                      res.rssi, res.snr, res.rawToF1, res.rawToF2);
      } else {
        Serial.println(F("[WARN] Could not parse extended ranging telemetry."));
      }
    } else {
      Serial.printf("FAILED (code %d)\n", state);
    }

    delay(200); // 5 Hz polling loop
  } else {
    // Slave mode is interrupt/hardware driven inside LR2021
    delay(500);
  }
}
