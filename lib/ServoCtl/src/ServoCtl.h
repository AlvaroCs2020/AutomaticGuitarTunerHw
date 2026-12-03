#pragma once
#include <Arduino.h>
#include <Servo.h>

// Wrapper simple sobre la libreria Servo del core STM32 (pulsos por timer, cualquier pin).
class ServoCtl {
public:
  static constexpr uint16_t MIN_US = 500;
  static constexpr uint16_t MAX_US = 2500;

  // Inicializa el servo en el pin dado (ej. PB12). Devuelve true si se pudo adjuntar.
  bool begin(uint8_t pin, uint16_t minUs = MIN_US, uint16_t maxUs = MAX_US);
  void end();

  void writeAngle(uint8_t deg);         // 0..180
  void writeMicros(uint16_t us);        // ancho de pulso directo
  // Servo de rotacion continua: -100 (max reversa) .. 0 (parado) .. +100 (max adelante)
  void writeSpeed(int8_t pct);

  uint8_t angle();                      // ultimo angulo escrito
  bool attached() { return _servo.attached(); }

private:
  Servo _servo;
  uint16_t _minUs = MIN_US, _maxUs = MAX_US;
};
