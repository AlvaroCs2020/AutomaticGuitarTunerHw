#include "ServoCtl.h"

bool ServoCtl::begin(uint8_t pin, uint16_t minUs, uint16_t maxUs) {
  _minUs = minUs;
  _maxUs = maxUs;
  return _servo.attach(pin, minUs, maxUs) != 0;
}

void ServoCtl::end() { _servo.detach(); }

void ServoCtl::writeAngle(uint8_t deg) { _servo.write(constrain(deg, 0, 180)); }

void ServoCtl::writeMicros(uint16_t us) { _servo.writeMicroseconds(us); }

uint8_t ServoCtl::angle() { return _servo.read(); }

// 1500 us = parado; +-100% llega a los extremos del rango configurado
void ServoCtl::writeSpeed(int8_t pct) {
  pct = constrain(pct, -100, 100);
  int32_t mid = (_minUs + _maxUs) / 2;
  int32_t half = (_maxUs - _minUs) / 2;
  _servo.writeMicroseconds(mid + half * pct / 100);
}
