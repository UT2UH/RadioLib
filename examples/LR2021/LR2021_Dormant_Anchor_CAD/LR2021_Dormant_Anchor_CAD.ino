/*
  LR2021_Dormant_Anchor_CAD.ino
  RadioLib - Dormant Tactical Ground Anchor (UGS) with Channel Activity Detection (CAD)

  Demonstrates:
  1. Low-power dormant duty-cycling using LoRa CAD (Channel Activity Detection).
  2. LR2021 stays in ultra-low power Standby/Sleep until a ranging chirp or
     swarm beacon preamble is detected.
  3. Upon channel activity detection, wakes up transceiver to Active Responder mode.

  Author: UT2UH @ Vectronis TActical
*/

#include <RadioLib.h>

#define LR_NSS_PIN   10
#define LR_DIO5_PIN  2
#define LR_NRST_PIN  3
#define LR_BUSY_PIN  9

LR2021 radio = new Module(LR_NSS_PIN, LR_DIO5_PIN, LR_NRST_PIN, LR_BUSY_PIN);
const uint32_t ANCHOR_ID = 0x00000001;

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  Serial.println(F("\n=== RadioLib LR2021 Dormant Tactical Ground Anchor (CAD Duty Cycle) ==="));

  ConfigLoRa_t config;
  config.frequency = 2400.0;
  config.bandwidth = 1625.0;
  config.spreadingFactor = 7;
  config.codingRate = 5;
  config.power = 13;

  int state = radio.begin(config);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("[ERROR] LR2021 begin failed: %d\n", state);
    while (true) delay(1000);
  }

  Serial.println(F("[UGS] Anchor initialized. Entering Dormant CAD Duty Cycle loop."));
}

void loop() {
  Serial.print(F("[CAD] Scanning 2.4 GHz channel for approaching UAV swarm... "));

  // Perform blocking Channel Activity Detection
  int state = radio.scanChannel();

  if (state == RADIOLIB_CHANNEL_FREE) {
    Serial.println(F("FREE. Sleeping 3000 ms."));
    radio.sleep();
    delay(3000);
  } else if (state == RADIOLIB_PREAMBLE_DETECTED) {
    Serial.println(F("PREAMBLE DETECTED! Swarm approaching!"));
    Serial.println(F("[UGS] Transitioning to ACTIVE RESPONDER mode for 30 seconds..."));

    radio.startRanging(false, ANCHOR_ID);
    uint32_t activeUntil = millis() + 30000;
    while (millis() < activeUntil) {
      delay(500);
      Serial.print(F("."));
    }
    Serial.println(F("\n[UGS] Active window elapsed. Returning to Dormant CAD sleep."));
    radio.finishRanging();
  } else {
    Serial.printf("Error during scan: %d\n", state);
    delay(1000);
  }
}
