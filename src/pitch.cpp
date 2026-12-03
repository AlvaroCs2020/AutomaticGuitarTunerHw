#include "pitch.h"

namespace pitch {

static int16_t buf[N_SAMPLES];

// Biquad Butterworth de 2do orden (forma directa II transpuesta)
struct Biquad { float b0, b1, b2, a1, a2, z1, z2; };

static void makeBiquad(Biquad& f, float fc, bool highpass) {
  const float w0 = 2.0f * PI * fc / (float)SAMPLE_RATE_HZ;
  const float cs = cosf(w0), alpha = sinf(w0) / (2.0f * 0.70710678f);  // Q = 1/sqrt2
  const float a0 = 1.0f + alpha;
  if (highpass) {
    f.b0 = (1.0f + cs) / 2.0f / a0; f.b1 = -(1.0f + cs) / a0; f.b2 = f.b0;
  } else {
    f.b0 = (1.0f - cs) / 2.0f / a0; f.b1 = (1.0f - cs) / a0;  f.b2 = f.b0;
  }
  f.a1 = -2.0f * cs / a0;
  f.a2 = (1.0f - alpha) / a0;
  f.z1 = f.z2 = 0.0f;
}

static inline float process(Biquad& f, float x) {
  float y = f.b0 * x + f.z1;
  f.z1 = f.b1 * x - f.a1 * y + f.z2;
  f.z2 = f.b2 * x - f.a2 * y;
  return y;
}

static uint8_t oversample = 4;
static float readUs = 0.0f;
static float periodUs = 1000000.0f / (float)SAMPLE_RATE_HZ;  // periodo real medido

void init(uint8_t pin) {
  analogRead(pin);  // primera lectura: configura el ADC
  const uint16_t reps = 256;
  uint32_t t0 = micros();
  for (uint16_t i = 0; i < reps; i++) analogRead(pin);
  readUs = (float)(micros() - t0) / (float)reps;

  const float budgetUs = 0.7f * (1000000.0f / (float)SAMPLE_RATE_HZ);
  oversample = 1;
  while (oversample < MAX_OVERSAMPLE && (float)(oversample * 2) * readUs <= budgetUs) oversample *= 2;
}

uint8_t oversampling() { return oversample; }
float analogReadUs() { return readUs; }
float actualFs() { return 1000000.0f / periodUs; }

void capture(uint8_t pin) {
  const uint32_t period_us = 1000000UL / SAMPLE_RATE_HZ;
  uint32_t next = micros();
  uint32_t tFirst = 0, tLast = 0;
  for (uint16_t i = 0; i < N_SAMPLES; i++) {
    while ((int32_t)(micros() - next) < 0) {}
    next += period_us;
    if (i == 0) tFirst = micros();
    if (i == N_SAMPLES - 1) tLast = micros();
    // Promedio de 'oversample' lecturas por muestra (baja el ruido del ADC);
    // se guarda con FRAC_BITS bits fraccionarios.
    int32_t acc = 0;
    for (uint8_t k = 0; k < oversample; k++) acc += analogRead(pin);
    buf[i] = (int16_t)((acc * SCALE + oversample / 2) / oversample);
  }
  // Periodo real entre muestras (si el ADC se atrasa, fs real < SAMPLE_RATE_HZ)
  periodUs = (float)(tLast - tFirst) / (float)(N_SAMPLES - 1);
}

float detect(uint8_t target, uint16_t* amp, float* clarity, uint8_t* clipPct) {
  if (amp) *amp = 0;
  if (clarity) *clarity = 0;
  if (clipPct) *clipPct = 0;

  // 0) Saturacion: contar muestras pegadas a los rieles del ADC
  const int16_t clipLo = CLIP_MARGIN * SCALE;
  const int16_t clipHi = (4095 - CLIP_MARGIN) * SCALE;
  uint16_t clipped = 0;
  for (uint16_t i = 0; i < N_SAMPLES; i++)
    if (buf[i] <= clipLo || buf[i] >= clipHi) clipped++;
  const uint8_t pct = (uint8_t)((100UL * clipped) / N_SAMPLES);
  if (clipPct) *clipPct = pct;
  if (pct > CLIP_MAX_PCT) return -1.0f;  // ventana saturada: no es confiable

  // 1) Quitar DC y filtrar pasabanda (guitarra: fundamentales 82..330 Hz)
  int32_t sum = 0;
  for (uint16_t i = 0; i < N_SAMPLES; i++) sum += buf[i];
  const int16_t mean = sum / N_SAMPLES;

  static Biquad hp, lp;
  static bool init = false;
  if (!init) {
    makeBiquad(hp, HP_CUTOFF_HZ, true);
    makeBiquad(lp, LP_CUTOFF_HZ, false);
    init = true;
  }
  hp.z1 = hp.z2 = lp.z1 = lp.z2 = 0.0f;
  for (uint16_t i = 0; i < N_SAMPLES; i++) {
    float y = process(lp, process(hp, (float)(buf[i] - mean)));
    buf[i] = (int16_t)y;
  }

  // Descartar el arranque del filtro y medir amplitud pico-pico ya filtrada
  const int16_t* x = buf + FILTER_WARMUP;
  const uint16_t M = N_SAMPLES - FILTER_WARMUP;
  int16_t mn = 32767, mx = -32768;
  for (uint16_t i = 0; i < M; i++) {
    if (x[i] < mn) mn = x[i];
    if (x[i] > mx) mx = x[i];
  }
  const uint16_t ampCounts = (uint16_t)((mx - mn) / SCALE);
  if (amp) *amp = ampCounts;
  if ((mx - mn) < (int32_t)(MIN_AMPLITUDE * SCALE)) return -1.0f;  // silencio

  // 2) Ventana de lag alrededor de la cuerda objetivo (lag = fs / f)
  if (target >= N_STRINGS) return -1.0f;
  const float K = powf(2.0f, WINDOW_SEMITONES / 12.0f);
  const uint16_t lo = (uint16_t)floorf((float)SAMPLE_RATE_HZ / (STRING_HZ[target] * K));
  const uint16_t hi = (uint16_t)ceilf((float)SAMPLE_RATE_HZ * K / STRING_HZ[target]);
  static float nsdf[128];

  // NSDF(tau) = 2*sum(x[i]*x[i+tau]) / sum(x[i]^2 + x[i+tau]^2)
  for (uint16_t tau = lo - 1; tau <= hi + 1; tau++) {
    int64_t acf = 0, energy = 0;
    for (uint16_t i = 0; i < M - tau; i++) {
      int32_t a = x[i], b = x[i + tau];
      acf += a * b;
      energy += a * a + b * b;
    }
    nsdf[tau] = energy ? (2.0f * (float)acf / (float)energy) : 0.0f;
  }

  // 3) Mejor pico local dentro de la ventana
  float best = 0.0f;
  uint16_t bestTau = 0;
  for (uint16_t tau = lo; tau <= hi; tau++) {
    if (nsdf[tau] > nsdf[tau - 1] && nsdf[tau] >= nsdf[tau + 1] && nsdf[tau] > best) {
      best = nsdf[tau];
      bestTau = tau;
    }
  }
  if (clarity) *clarity = best;
  const float needClarity = (ampCounts < WEAK_AMPLITUDE) ? WEAK_MIN_CLARITY : MIN_CLARITY;
  if (!bestTau || best < needClarity) return -1.0f;  // no periodica (ruido)

  // 4) Interpolacion parabolica para precision sub-muestra
  float a = nsdf[bestTau - 1], b = nsdf[bestTau], c2 = nsdf[bestTau + 1];
  float denom = a - 2.0f * b + c2;
  float shift = (denom != 0.0f) ? 0.5f * (a - c2) / denom : 0.0f;
  return 1000000.0f / (((float)bestTau + shift) * periodUs);
}

}  // namespace pitch
