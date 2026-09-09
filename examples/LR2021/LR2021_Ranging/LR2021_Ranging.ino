/*
  RadioLib LR2021 Ranging & Doppler Velocity Example

  This example performs ranging exchange between two
  Semtech LR2021 LoRa transceiver modules. Extended ranging
  measures both:
  1. Distance (Doppler-compensated Time-of-Flight)
  2. Relative Velocity (Doppler frequency shift between forward/reverse chirps)

  Hardware requirements:
  - 2x Semtech LR2021 modules (Master / Initiator and Slave / Responder)
  - Connected via SPI to ESP32 / Arduino / RP2040

  Semtech LR2021 driver equivalence:
  - RadioLib LR2021::startRanging(true, addr)  <=> lr11xx_ranging_set_request_address() + lr11xx_radio_set_tx()
  - RadioLib LR2021::startRanging(false, addr) <=> lr11xx_ranging_set_address() + lr11xx_radio_set_rx()
  - RadioLib LR2021::getRangingResultExtended  <=> lr11xx_ranging_get_distance() [RAW_EXT mode]

  For full API reference, see:
  https://jgromes.github.io/RadioLib/
*/

// include the library
#include <RadioLib.h>

// LR2021 pinout (adjust according to your test board wiring):
// NSS pin:   10
// DIO5 pin:  2   (IRQ pin on LR2021)
// NRST pin:  3
// BUSY pin:  9
LR2021 radio = new Module(10, 2, 3, 9);

// Set to true for the Master (Initiator), false for the Slave (Responder / Anchor)
const bool isMaster = true;

// Shared 32-bit ranging address
const uint32_t rangingAddress = 0x12345678;

void setup() {
  Serial.begin(115200);
  while (!Serial) { delay(10); }

  Serial.println(F("=== RadioLib Semtech LR2021 Extended Ranging & Doppler Velocity Demo ==="));
  Serial.print(F("[LR2021] Initializing 2.4 GHz LoRa modem ... "));

  // Configure LoRa modem at 2400 MHz (2.4 GHz ISM band)
  ConfigLoRa_t config;
  config.frequency = 2400.0;
  config.bandwidth = 1625.0; // 1.625 MHz bandwidth for high precision ToF
  config.spreadingFactor = 7;
  config.codingRate = 5;     // 4/5
  config.power = 13;         // +13 dBm default output power

  int state = radio.begin(config);
  if (state == RADIOLIB_ERR_NONE) {
    Serial.println(F("success!"));
  } else {
    Serial.print(F("failed, code "));
    Serial.println(state);
    while (true) { delay(100); }
  }

  if (isMaster) {
    Serial.println(F("[LR2021] Configured as MASTER (Ranging Initiator)"));
  } else {
    Serial.println(F("[LR2021] Configured as SLAVE (Ranging Responder / Anchor)"));
    state = radio.startRanging(false, rangingAddress);
    if (state != RADIOLIB_ERR_NONE) {
      Serial.print(F("Slave startRanging failed: "));
      Serial.println(state);
    }
  }
}

void loop() {
  if (isMaster) {
    Serial.print(F("[LR2021] Initiating ranging exchange ... "));

    // Blocking ranging exchange with 10s timeout
    int state = radio.range(true, rangingAddress);

    if (state == RADIOLIB_ERR_NONE) {
      Serial.println(F("success!"));

      // Read Doppler-compensated distance and relative radial velocity
      float distance = 0.0f;
      float velocity = 0.0f;
      float rssi = 0.0f;

      int16_t res = radio.getRangingResultExtended(&distance, &velocity, &rssi);
      if (res == RADIOLIB_ERR_NONE) {
        Serial.print(F("[LR2021] Distance: "));
        Serial.print(distance, 2);
        Serial.print(F(" m | Velocity: "));
        Serial.print(velocity, 2);
        Serial.print(F(" m/s ("));
        if (abs(velocity) < 0.3f) {
          Serial.print(F("Stationary"));
        } else if (velocity > 0.0f) {
          Serial.print(F("Receding / Moving away"));
        } else {
          Serial.print(F("Approaching / Moving closer"));
        }
        Serial.print(F(") | RSSI: "));
        Serial.print(rssi, 1);
        Serial.println(F(" dBm"));
      } else {
        Serial.print(F("getRangingResultExtended failed, code "));
        Serial.println(res);
      }

    } else if (state == RADIOLIB_ERR_RANGING_TIMEOUT) {
      Serial.println(F("timed out!"));
    } else {
      Serial.print(F("failed, code "));
      Serial.println(state);
    }

    // Wait before next measurement
    delay(1000);

  } else {
    // Slave mode: monitoring responder events
    uint16_t exchValid = 0, reqValid = 0, respDone = 0, timeout = 0, reqDisc = 0;
    radio.getRangingStats(&exchValid, &reqValid, &respDone, &timeout, &reqDisc);

    static uint16_t lastRespDone = 0;
    if (respDone != lastRespDone) {
      lastRespDone = respDone;
      Serial.print(F("[SLAVE] Responded to ranging request! Total: "));
      Serial.println(respDone);
    }

    delay(50);
  }
}
