#include "LR2021.h"

#include "../LR11x0/LR_common.h"

#include <string.h>
#include <math.h>

#if !RADIOLIB_EXCLUDE_LR2021

int16_t LR2021::setRangingAddr(uint32_t addr, uint8_t checkLen) {
  uint8_t buff[] = { 
    (uint8_t)((addr >> 24) & 0xFF), (uint8_t)((addr >> 16) & 0xFF),
    (uint8_t)((addr >> 8) & 0xFF), (uint8_t)(addr & 0xFF),
    checkLen,
  };
  return(this->SPIcommand(RADIOLIB_LR2021_CMD_SET_RANGING_ADDR, true, buff, sizeof(buff)));
}

int16_t LR2021::setRangingReqAddr(uint32_t addr) {
  uint8_t buff[] = { 
    (uint8_t)((addr >> 24) & 0xFF), (uint8_t)((addr >> 16) & 0xFF),
    (uint8_t)((addr >> 8) & 0xFF), (uint8_t)(addr & 0xFF),
  };
  return(this->SPIcommand(RADIOLIB_LR2021_CMD_SET_RANGING_REQ_ADDR, true, buff, sizeof(buff)));
}

int16_t LR2021::getRangingResult(uint8_t type, uint32_t* rng1, uint8_t* rssi1, uint32_t* rng2) {
  const uint8_t reqBuff[] = { type };
  uint8_t rplBuff[7] = { 0 };

  //! \TODO: [LR2021] implement AGC gains readout
  size_t rplLen = (type == RADIOLIB_LR2021_RANGING_RESULT_TYPE_RAW_EXT) ? 7 : 4;
  int16_t state = this->SPIcommand(RADIOLIB_LR2021_CMD_GET_RANGING_RESULT, false, rplBuff, sizeof(rplBuff), reqBuff, rplLen);
  
  if(rng1) { *rng1 = ((uint32_t)(rplBuff[0]) << 16) | ((uint32_t)(rplBuff[1]) << 8) | (uint32_t)rplBuff[2]; }
  if(rssi1) { *rssi1 = rplBuff[3]; }
  if(rng2 && (type == RADIOLIB_LR2021_RANGING_RESULT_TYPE_RAW_EXT)) {
    *rng2 = ((uint32_t)(rplBuff[4]) << 16) | ((uint32_t)(rplBuff[5]) << 8) | (uint32_t)rplBuff[6];
  }

  return(state);
}

int16_t LR2021::getRangingStats(uint16_t* exchangeValid, uint16_t* requestValid, uint16_t* responseDone, uint16_t* timeout, uint16_t* requestDiscarded) {
  uint8_t buff[10] = { 0 };
  int16_t state = this->SPIcommand(RADIOLIB_LR2021_CMD_GET_RANGING_STATS, false, buff, sizeof(buff));
  if(exchangeValid) { *exchangeValid = ((uint16_t)(buff[0]) << 8) | (uint16_t)buff[1]; }
  if(requestValid) { *requestValid = ((uint16_t)(buff[2]) << 8) | (uint16_t)buff[3]; }
  if(responseDone) { *responseDone = ((uint16_t)(buff[4]) << 8) | (uint16_t)buff[5]; }
  if(timeout) { *timeout = ((uint16_t)(buff[6]) << 8) | (uint16_t)buff[7]; }
  if(requestDiscarded) { *requestDiscarded = ((uint16_t)(buff[8]) << 8) | (uint16_t)buff[9]; }
  return(state);
}

int16_t LR2021::setRangingTxRxDelay(uint32_t delay) {
  return(this->setU32(RADIOLIB_LR2021_CMD_SET_RANGING_TX_RX_DELAY, delay));
}

int16_t LR2021::setRangingParams(bool spyMode, uint8_t nbSymbols) {
  uint8_t buff[] = { (uint8_t)(((uint8_t)spyMode << 6) | (nbSymbols & 0x3F)) };
  return(this->SPIcommand(RADIOLIB_LR2021_CMD_SET_RANGING_PARAMS, true, buff, sizeof(buff)));
}

int16_t LR2021::range(bool master, uint32_t addr, float* distance, float* rssi, uint32_t timeoutMs) {
  // start ranging
  int16_t state = startRanging(master, addr);
  RADIOLIB_ASSERT(state);

  // wait until ranging is finished
  Module* mod = this->getMod();
  RadioLibTime_t start = mod->hal->millis();
  while(!mod->hal->digitalRead(mod->getIrq())) {
    mod->hal->yield();
    if(mod->hal->millis() - start > timeoutMs) {
      (void)finishRanging();
      return(RADIOLIB_ERR_RANGING_TIMEOUT);
    }
  }

  // extract ranging result if requested
  if(distance) {
    *distance = getRangingResult();
  }
  if(rssi) {
    uint32_t dummy = 0;
    uint8_t rawRssi = 0;
    (void)getRangingResult(RADIOLIB_LR2021_RANGING_RESULT_TYPE_RAW, &dummy, &rawRssi, NULL);
    *rssi = (float)rawRssi / -2.0f;
  }

  return(finishRanging());
}

int16_t LR2021::startRanging(bool master, uint32_t addr, uint8_t checkLen) {
  // check active modem
  uint8_t modem = RADIOLIB_LR2021_PACKET_TYPE_NONE;
  int16_t state = getPacketType(&modem);
  RADIOLIB_ASSERT(state);
  if(!((modem == RADIOLIB_LR2021_PACKET_TYPE_LORA) || (modem == RADIOLIB_LR2021_PACKET_TYPE_RTTOF))) {
    return(RADIOLIB_ERR_WRONG_MODEM);
  }

  // set mode to standby
  state = standby();
  RADIOLIB_ASSERT(state);

  // set modulation parameters
  state = setLoRaModulationParams(this->spreadingFactor, this->bandwidth, this->codingRate, this->ldrOptimize);
  RADIOLIB_ASSERT(state);

  // set packet parameters
  state = setLoRaPacketParams(this->preambleLengthLoRa, this->headerType, 0, this->crcTypeLoRa, this->invertIQEnabled);
  RADIOLIB_ASSERT(state);

  // set ranging address and parameters
  if(master) {
    state = setRangingReqAddr(addr);
    RADIOLIB_ASSERT(state);
  } else {
    state = setRangingAddr(addr, checkLen);
    RADIOLIB_ASSERT(state);
  }

  state = setRangingParams(false, 12);
  RADIOLIB_ASSERT(state);

  // set DIO pin mapping for ranging events
  uint32_t irqMask = master ? (RADIOLIB_LR2021_IRQ_RNG_EXCH_VALID | RADIOLIB_LR2021_IRQ_RNG_TIMEOUT) :
                              (RADIOLIB_LR2021_IRQ_RNG_RESP_DONE | RADIOLIB_LR2021_IRQ_RNG_REQ_VALID | RADIOLIB_LR2021_IRQ_RNG_TIMEOUT);
  state = setDioIrqConfig(this->irqDioNum, irqMask);
  RADIOLIB_ASSERT(state);

  // clear interrupt flags
  state = clearIrqState(RADIOLIB_LR2021_IRQ_ALL);
  RADIOLIB_ASSERT(state);

  // start ranging exchange
  if(master) {
    this->mod->setRfSwitchState(Module::MODE_TX);
    state = setTx(RADIOLIB_LR2021_TX_TIMEOUT_NONE);
  } else {
    this->mod->setRfSwitchState(Module::MODE_RX);
    state = setRx(RADIOLIB_LR2021_RX_TIMEOUT_INF);
  }

  return(state);
}

int16_t LR2021::finishRanging() {
  // clear interrupt flags
  int16_t state = clearIrqState(RADIOLIB_LR2021_IRQ_ALL);
  RADIOLIB_ASSERT(state);

  // set mode to standby
  state = standby();
  RADIOLIB_ASSERT(state);

  // restore back to LoRa communication
  state = config(RADIOLIB_LR2021_PACKET_TYPE_LORA);
  RADIOLIB_ASSERT(state);

  // restore modulation and packet parameters
  state = setLoRaModulationParams(this->spreadingFactor, this->bandwidth, this->codingRate, this->ldrOptimize);
  RADIOLIB_ASSERT(state);

  return(setLoRaPacketParams(this->preambleLengthLoRa, this->headerType, 
         (this->headerType == RADIOLIB_LRXXXX_LORA_HEADER_IMPLICIT) ? this->implicitLen : RADIOLIB_LR2021_MAX_PACKET_LENGTH, 
         this->crcTypeLoRa, this->invertIQEnabled));
}

int32_t LR2021::getRangingResultRaw() {
  uint32_t rng1 = 0;
  uint8_t rssi1 = 0;
  int16_t state = getRangingResult(RADIOLIB_LR2021_RANGING_RESULT_TYPE_RAW, &rng1, &rssi1, NULL);
  if(state != RADIOLIB_ERR_NONE) {
    return(0);
  }
  return((int32_t)rng1);
}

float LR2021::getRangingResult() {
  int32_t raw = getRangingResultRaw();
  if(this->bandwidthKhz <= 0.0f) {
    return(0.0f);
  }
  return((float)raw * 150.0f / (4.096f * this->bandwidthKhz));
}

int16_t LR2021::getRangingResultExtended(float* distance_m, float* velocity_mps, float* rssi) {
  if(this->bandwidthKhz <= 0.0f) {
    return(RADIOLIB_ERR_INVALID_BANDWIDTH);
  }

  uint32_t rng1 = 0;
  uint32_t rng2 = 0;
  uint8_t rawRssi = 0;
  int16_t state = getRangingResult(RADIOLIB_LR2021_RANGING_RESULT_TYPE_RAW_EXT, &rng1, &rawRssi, &rng2);
  RADIOLIB_ASSERT(state);

  float d1 = (float)((int32_t)rng1) * 150.0f / (4.096f * this->bandwidthKhz);
  float d2 = (float)((int32_t)rng2) * 150.0f / (4.096f * this->bandwidthKhz);

  // Compensated distance: average of forward and reverse chirps cancels Doppler shift
  if(distance_m) {
    *distance_m = (d1 + d2) / 2.0f;
  }

  // Symbol duration in seconds: T_sym = (2^SF) / BW
  // Between rng1 (preamble/header ToF) and rng2 (tail ToF), time separation is ~12 symbols (set in setRangingParams)
  if(velocity_mps) {
    float t_sym = (float)(1UL << this->spreadingFactor) / (this->bandwidthKhz * 1000.0f);
    float delta_t = 12.0f * t_sym;
    if(delta_t > 0.0f) {
      *velocity_mps = (d2 - d1) / delta_t;
    } else {
      *velocity_mps = 0.0f;
    }
  }

  if(rssi) {
    *rssi = (float)rawRssi / -2.0f;
  }

  return(RADIOLIB_ERR_NONE);
}

int16_t LR2021::getRangingResultExtended(RangingResultExtended_t& result) {
  if(this->bandwidthKhz <= 0.0f) {
    result.valid = false;
    return(RADIOLIB_ERR_INVALID_BANDWIDTH);
  }

  uint32_t rng1 = 0;
  uint32_t rng2 = 0;
  uint8_t rawRssi = 0;
  int16_t state = getRangingResult(RADIOLIB_LR2021_RANGING_RESULT_TYPE_RAW_EXT, &rng1, &rawRssi, &rng2);
  if(state != RADIOLIB_ERR_NONE) {
    result.valid = false;
    return(state);
  }

  result.rawToF1 = rng1;
  result.rawToF2 = rng2;
  float d1 = (float)((int32_t)rng1) * 150.0f / (4.096f * this->bandwidthKhz);
  float d2 = (float)((int32_t)rng2) * 150.0f / (4.096f * this->bandwidthKhz);

  result.distance = (d1 + d2) / 2.0f;
  float t_sym = (float)(1UL << this->spreadingFactor) / (this->bandwidthKhz * 1000.0f);
  float delta_t = 12.0f * t_sym;
  result.velocity = (delta_t > 0.0f) ? ((d2 - d1) / delta_t) : 0.0f;
  result.rssi = (float)rawRssi / -2.0f;
  result.snr = this->getSNR();
  result.valid = true;
  return(RADIOLIB_ERR_NONE);
}

int16_t LR2021::startPassiveRanging(uint32_t filterAddress, uint8_t checkLen) {
  if(filterAddress != 0) {
    int16_t state = setRangingAddress(filterAddress, checkLen);
    RADIOLIB_ASSERT(state);
  }
  return(this->startReceive());
}

#endif
