#pragma once
#include <Arduino.h>

// Detector de frecuencia fundamental para el afinador.
// Captura una ventana de muestras del ADC a frecuencia fija y estima el
// pitch con autocorrelacion normalizada (NSDF) + interpolacion parabolica.

namespace pitch {

constexpr uint32_t SAMPLE_RATE_HZ = 8000;   // fs de muestreo
constexpr uint16_t N_SAMPLES      = 2048;   // ventana = 256 ms (~20 periodos de E2)

// Afinacion estandar (de grave a aguda). Solo se aceptan frecuencias cerca de estas.
constexpr uint8_t  N_STRINGS = 6;
constexpr float    STRING_HZ[N_STRINGS]   = {82.41f, 110.00f, 146.83f, 196.00f, 246.94f, 329.63f};
constexpr const char* STRING_NAME[N_STRINGS] = {"E2", "A2", "D3", "G3", "B3", "E4"};
constexpr float    WINDOW_SEMITONES = 1.8f;  // tolerancia +/- alrededor de cada cuerda
constexpr float    HP_CUTOFF_HZ   = 65.0f;  // pasa-altos: corta rumble/ventilador/red
constexpr float    LP_CUTOFF_HZ   = 450.0f; // pasa-bajos: corta ruido agudo y armonicos altos
constexpr uint16_t FILTER_WARMUP  = 256;    // muestras descartadas al arrancar el filtro

// Muestras guardadas con 2 bits fraccionarios (x4) para conservar la resolucion que
// gana el sobremuestreo. Las constantes de abajo estan en cuentas ADC de 12 bits (0..4095).
constexpr uint8_t  FRAC_BITS      = 2;
constexpr int32_t  SCALE          = 1 << FRAC_BITS;

constexpr uint16_t MIN_AMPLITUDE  = 12;     // pico-pico minimo (ya filtrado) para aceptar señal
constexpr float    MIN_CLARITY    = 0.60f;  // 0..1, que tan periodica es la señal
// Señal debil (pico-pico < WEAK_AMPLITUDE) se acepta solo si es MUY periodica: el ruido
// grave del ambiente, ya filtrado, parece periodico (~0.6-0.7) pero una cuerda real da mas.
constexpr uint16_t WEAK_AMPLITUDE   = 40;
constexpr float    WEAK_MIN_CLARITY = 0.80f;

// Saturacion: una muestra a menos de CLIP_MARGIN cuentas de 0 o 4095 cuenta como recortada.
// Si mas de CLIP_MAX_PCT % de la ventana esta recortada se descarta (golpe/saturacion).
constexpr uint16_t CLIP_MARGIN    = 6;
constexpr uint8_t  CLIP_MAX_PCT   = 5;

constexpr uint8_t  MAX_OVERSAMPLE = 16;     // lecturas del ADC promediadas por muestra (tope)

// Mide cuanto tarda analogRead y elige el sobremuestreo maximo (potencia de 2, <=16)
// que entra en ~70% del periodo de muestreo. Llamar una vez en setup().
void init(uint8_t pin);
uint8_t oversampling();    // lecturas promediadas por muestra
float   analogReadUs();    // duracion medida de una analogRead (us)
float   actualFs();        // fs real medida en la ultima captura (Hz); ~SAMPLE_RATE_HZ si no hay atrasos

// Captura una ventana (bloqueante, ~256 ms) desde el pin dado.
void capture(uint8_t pin);

// Analiza la ultima ventana capturada buscando SOLO cerca de la cuerda 'target'
// (indice 0..5 en STRING_HZ). Evita confundir armonicos con otras cuerdas.
// Devuelve la frecuencia en Hz, o <0 si no hay señal / no es periodica / esta saturada.
// Opcionalmente devuelve amplitud pico-pico filtrada (cuentas ADC), claridad (0..1)
// y porcentaje de muestras recortadas, para calibrar.
float detect(uint8_t target, uint16_t* amp = nullptr, float* clarity = nullptr,
             uint8_t* clipPct = nullptr);

}  // namespace pitch
