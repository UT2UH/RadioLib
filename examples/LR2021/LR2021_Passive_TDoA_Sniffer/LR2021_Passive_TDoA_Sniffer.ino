/*
  LR2021_Passive_TDoA_Sniffer.ino
  RadioLib - 100% Passive Stealth Ranging Receiver (TDoA Hyperbolic Positioning)

  Demonstrates:
  1. Operating LR2021 in pure passive receive mode (0 mW RF transmission).
  2. Timestamping arrival of pseudolite anchor synchronization beacons.
  3. Complete electronic radio silence for EW stealth and low battery footprint.

  Author: UT2UH @ Vectronis TActical
*/

#include <RadioLib.h>

#define LR_NSS_PIN   10
#define LR_DIO5_PIN  2
#define LR_NRST_PIN  3
#define LR_BUSY_PIN  9

LR2021 radio = new Module(LR_NSS_PIN, LR_DIO5_PIN, LR_NRST_PIN, LR_BUSY_PIN);
volatile bool packetReceived = false;

#if defined(ESP8266) || defined(ESP32)
  ICACHE_RAM_ATTR
#endif
void setFlag(void) {
  packetReceived = true;
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);
  Serial.println(F("\n=== RadioLib LR2021 Passive Stealth TDoA Sniffer (0 mW RF) ==="));

  ConfigLoRa_t config;
  config.frequency = 2400.0;
  config.bandwidth = 1625.0;
  config.spreadingFactor = 7;
  config.codingRate = 5;
  config.power = 0; // Transmit is disabled

  int state = radio.begin(config);
  if (state != RADIOLIB_ERR_NONE) {
    Serial.printf("[ERROR] LR2021 begin failed: %d\n", state);
    while (true) delay(1000);
  }

  radio.setPacketReceivedAction(setFlag);

  // Start passive listening on the ranging channel without transmitting responses
  state = radio.startPassiveRanging();
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println(F("[STEALTH] Passive Ranging Active. Listening for anchor chirps..."));
  } else {
    Serial.printf("[ERROR] startPassiveRanging failed: %d\n", state);
  }
}

void loop() {
  if (packetReceived) {
    packetReceived = false;
    uint32_t toa_micros = micros();

    String str;
    int state = radio.readData(str);

    if (state == RADIOLIB_ERR_NONE) {
      Serial.printf("[TDoA] Beacon RX @ %u us | RSSI: %.1f dBm | SNR: %.1f dB | Payload: %s\n",
                    toa_micros, radio.getRSSI(), radio.getSNR(), str.c_str());
    }

    // Resume listening
    radio.startPassiveRanging();
  }
}
