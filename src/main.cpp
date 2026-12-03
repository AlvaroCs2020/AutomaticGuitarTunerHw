#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "pitch.h"
#include <ServoCtl.h>

// Serial por USB nativo (CDC) de la Blue Pill: aparece como /dev/ttyACM*.
// Se programa por ST-Link y se lee por el cable USB (PA11/PA12).
// OLED SSD1306 128x64 por I2C1 remapeado: SDA=PB9, SCL=PB8.
// Boton (PA3) entre el pin y GND (pull-up interno, sin componentes externos): cambia la cuerda objetivo.

constexpr uint8_t  ADC_PIN         = A6;   // entrada del microfono (ADC: PA0-PA7, PB0, PB1)
constexpr uint8_t  BUTTON_PIN      = PB0;
constexpr uint32_t MIN_PRESS_MS    = 25;   // pulsacion mas corta que esto = rebote/ruido
constexpr uint32_t LOCKOUT_MS      = 150;  // guarda despues de una pulsacion valida
constexpr uint32_t SELECT_SHOW_MS  = 1000;
constexpr uint32_t HOLD_MS         = 1000; // mantener la ultima lectura valida este tiempo
constexpr uint8_t  MEDIAN_N        = 3;    // mediana de las ultimas N lecturas validas

constexpr uint8_t  SERVO_PIN       = PB12;
static ServoCtl servo;

// ---- Maquina de estados de afinacion automatica ----
// Boton 2 (PA4, a GND con pull-up interno) inicia la afinacion.
constexpr uint8_t  TUNE_BUTTON_PIN = PA4;
constexpr float    TOLERANCE_CENTS = 5.0f;   // afinada si esta a menos de +-5 cents de la nota objetivo
constexpr int8_t   TUNE_SPEED_FAST = 30;     // % de velocidad cuando esta lejos de la nota
constexpr int8_t   TUNE_SPEED_FINE = 15;     // % de velocidad para el ajuste fino
constexpr float    FINE_BAND_CENTS = 30.0f;  // a menos de +-30 cents se usa el ajuste fino
constexpr int8_t   TENSE_DIR       = -1;     // signo que TENSA la cuerda (cambiar a -1 si gira al reves)
constexpr uint32_t MESSAGE_MS      = 1500;   // tiempo que se muestran los avisos en la OLED
constexpr uint32_t TUNING_MS       = 500;   // tiempo girando antes de volver a medir



enum class State : uint8_t { IDLE, PREPARE_FOR_TUNING, WAITING_FOR_MEASUREMENT, TUNING };
static State state = State::IDLE;
static uint32_t tuningStartMs = 0;
static const char* const STATE_NAME[] = {"IDLE", "PREPARE", "WAITING", "TUNING"};

static Adafruit_SSD1306 oled(128, 64, &Wire, -1);
static bool oledOk = false;

static void showSelection();
static void showMessage(const char* l1, const char* l2, uint32_t ms);
static void resetSmoothing();
static uint8_t target = 0;                 // cuerda buscada (indice en pitch::STRING_HZ)
static volatile bool buttonFlag = false;
static volatile bool pressing = false;
static volatile uint32_t pressStartMs = 0;
static volatile uint32_t lastValidMs = 0;

// Antirrebote por software (boton sin componentes externos): interrupcion en ambos
// flancos. Una pulsacion es valida si estuvo apretada >= MIN_PRESS_MS; se registra al soltar.
static void onButton() {
  uint32_t now = millis();
  if (digitalRead(BUTTON_PIN) == LOW) {
    if (!pressing) {
      pressing = true;
      pressStartMs = now;
    }
  } else if (pressing) {
    pressing = false;
    if (now - pressStartMs >= MIN_PRESS_MS && now - lastValidMs >= LOCKOUT_MS) {
      lastValidMs = now;
      buttonFlag = true;
    }
  }
}

// Suavizado: mediana de las ultimas lecturas validas + mantener el valor HOLD_MS
static float    recent[MEDIAN_N];
static uint8_t  recentCount = 0, recentIdx = 0;
static uint32_t lastReadingMs = 0;
static float    shown = -1.0f;   // valor que se muestra (<0 = sin señal)

static void resetSmoothing() {
  recentCount = 0;
  recentIdx = 0;
  shown = -1.0f;
}

static float medianOf(const float* v, uint8_t n) {
  float s[MEDIAN_N];
  for (uint8_t i = 0; i < n; i++) s[i] = v[i];
  for (uint8_t i = 1; i < n; i++) {           // insercion
    float k = s[i];
    int8_t j = i - 1;
    while (j >= 0 && s[j] > k) { s[j + 1] = s[j]; j--; }
    s[j + 1] = k;
  }
  return (n % 2) ? s[n / 2] : 0.5f * (s[n / 2 - 1] + s[n / 2]);
}

static void updateSmoothing(float f) {
  if (f > 0) {
    recent[recentIdx] = f;
    recentIdx = (recentIdx + 1) % MEDIAN_N;
    if (recentCount < MEDIAN_N) recentCount++;
    lastReadingMs = millis();
    shown = medianOf(recent, recentCount);
  } else if (shown > 0 && millis() - lastReadingMs > HOLD_MS) {
    resetSmoothing();
  }
}

// Avanza la cuerda objetivo, reinicia el suavizado y muestra la nota
static void nextTarget() {
  target = (target + 1) % pitch::N_STRINGS;
  resetSmoothing();
  if (oledOk) showSelection();
}

// Mensaje a pantalla completa por ms milisegundos (el loop sigue midiendo mientras tanto)
static uint32_t messageUntilMs = 0;
static void showMessage(const char* l1, const char* l2, uint32_t ms) {
  messageUntilMs = millis() + ms;
  if (!oledOk) return;
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);
  oled.setTextSize(2);
  oled.setCursor(0, 12);
  oled.print(l1);
  oled.setCursor(0, 38);
  oled.print(l2);
  oled.display();
}

// Pantalla del frecuencimetro
static void showFrequency(float f, uint16_t amp, float clr, uint8_t clip) {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print("Objetivo: ");
  oled.print(pitch::STRING_NAME[target]);

  oled.setTextSize(3);
  oled.setCursor(0, 22);
  if (f > 0) oled.print(f, 1);
  else       oled.print("---");

  oled.setTextSize(2);
  oled.setCursor(100, 48);
  oled.print("Hz");
  oled.display();
}


// Pantalla de seleccion de tono (nota en notacion americana)
static void showSelection() {
  oled.clearDisplay();
  oled.setTextColor(SSD1306_WHITE);

  oled.setTextSize(1);
  oled.setCursor(0, 0);
  oled.print("Cuerda ");
  oled.print(pitch::N_STRINGS - target);  // E2 = 6ta cuerda ... E4 = 1ra
  oled.print("  ");
  oled.print(pitch::STRING_HZ[target], 2);
  oled.print(" Hz");

  oled.setTextSize(5);
  oled.setCursor(30, 20);
  oled.print(pitch::STRING_NAME[target]);
  oled.display();
}
// ---- Diagnostico de la OLED (I2C). Se reimprime cada 5 s para verlo con pio device monitor ----
static uint8_t  oledAddr = 0;                 // direccion que respondio (0 = ninguna)
static int8_t   idleSda = -1, idleScl = -1;   // nivel de reposo de SDA/SCL antes de iniciar I2C
static int8_t   probeErr[2] = {-1, -1};       // endTransmission en 0x3C y 0x3D
static uint32_t probeMs = 0;                  // cuanto tardo el sondeo
static uint8_t  scanFound[8];
static uint8_t  scanCount = 0;
static bool     scanned = false;
static uint32_t lastReportMs = 0;
static int8_t   sdaAfterRec = -1, sclAfterRec = -1;  // niveles tras la recuperacion de bus (-1 = no hizo falta)
static bool     busFree = true;                      // SDA y SCL en 1 (bus utilizable)

static const char* i2cErrText(int8_t e) {
  switch (e) {
    case 0:  return "OK (ACK)";
    case 1:  return "dato muy largo";
    case 2:  return "NACK en direccion (nadie responde)";
    case 3:  return "NACK en dato";
    case 4:  return "error de bus";
    case 5:  return "TIMEOUT (bus trabado / sin pull-ups?)";
    default: return "sin probar";
  }
}

static int8_t i2cProbe(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (int8_t)Wire.endTransmission();
}

// Recuperacion de bus I2C: si un esclavo quedo a mitad de una transferencia (tipico tras
// reiniciar el micro) mantiene SDA en 0. 9 pulsos de SCL lo terminan; luego un STOP.
static void i2cBusRecovery() {
  pinMode(PB8, OUTPUT_OPEN_DRAIN);
  digitalWrite(PB8, HIGH);
  pinMode(PB9, INPUT);
  for (uint8_t i = 0; i < 9 && digitalRead(PB9) == LOW; i++) {
    digitalWrite(PB8, LOW);
    delayMicroseconds(10);
    digitalWrite(PB8, HIGH);
    delayMicroseconds(10);
  }
  // STOP: SDA sube mientras SCL esta en alto
  digitalWrite(PB8, LOW);
  pinMode(PB9, OUTPUT_OPEN_DRAIN);
  digitalWrite(PB9, LOW);
  delayMicroseconds(10);
  digitalWrite(PB8, HIGH);
  delayMicroseconds(10);
  digitalWrite(PB9, HIGH);
  delayMicroseconds(10);
  pinMode(PB9, INPUT);
  pinMode(PB8, INPUT);
  delayMicroseconds(10);
  sdaAfterRec = digitalRead(PB9);
  sclAfterRec = digitalRead(PB8);
}

static void initOled() {
  // Nivel de reposo de las lineas antes de que Wire las tome: con un modulo OLED conectado
  // (que trae pull-ups) ambas deberian leerse en 1.
  pinMode(PB8, INPUT);
  pinMode(PB9, INPUT);
  delay(2);
  idleScl = digitalRead(PB8);
  idleSda = digitalRead(PB9);
  busFree = idleSda && idleScl;
  if (!busFree) {
    i2cBusRecovery();
    busFree = sdaAfterRec && sclAfterRec;
  }

  Wire.setSDA(PB9);
  Wire.setSCL(PB8);
  Wire.begin();
  Wire.setClock(400000);

  uint32_t t0 = millis();
  probeErr[0] = i2cProbe(0x3C);
  probeErr[1] = (probeErr[0] == 0) ? -1 : i2cProbe(0x3D);
  if (probeErr[0] == 0) oledAddr = 0x3C;
  else if (probeErr[1] == 0) oledAddr = 0x3D;

  // Si ninguna de las dos responde pero el bus no esta trabado, escanear todo para ver
  // si hay algo en otra direccion (ej. otro modulo o cableado cruzado).
  // (no se escanea si el bus sigue trabado tras la recuperacion: solo demora el arranque)
  if (!oledAddr && busFree && probeErr[0] != 5 && probeErr[1] != 5) {
    for (uint8_t a = 1; a < 127 && scanCount < sizeof(scanFound); a++) {
      if (a == 0x3C || a == 0x3D) continue;
      if (i2cProbe(a) == 0) scanFound[scanCount++] = a;
    }
    scanned = true;
  }
  probeMs = millis() - t0;

  // begin() de Adafruit devuelve true aunque no haya pantalla, y sin OLED cada display()
  // acumula timeouts de I2C (100 ms c/u). Por eso solo se inicia si algo respondio (ACK).
  oledOk = oledAddr && oled.begin(SSD1306_SWITCHCAPVCC, oledAddr);
}

static void printOledReport() {
  SerialUSB.print("OLED: reposo SDA(PB9)=");
  SerialUSB.print(idleSda);
  SerialUSB.print(" SCL(PB8)=");
  SerialUSB.print(idleScl);
  SerialUSB.print(" | 0x3C: ");
  SerialUSB.print(i2cErrText(probeErr[0]));
  SerialUSB.print(" | 0x3D: ");
  SerialUSB.print(i2cErrText(probeErr[1]));
  if (sdaAfterRec >= 0) {
    SerialUSB.print(" | recuperacion: SDA=");
    SerialUSB.print(sdaAfterRec);
    SerialUSB.print(" SCL=");
    SerialUSB.print(sclAfterRec);
    SerialUSB.print(busFree ? " (bus liberado)" : " [!] sigue en 0: corto a GND o modulo trabado, apagar y prender la OLED");
  }
  SerialUSB.print(" | sondeo ");
  SerialUSB.print(probeMs);
  SerialUSB.print(" ms");
  if (scanned) {
    SerialUSB.print(" | escaneo: ");
    if (!scanCount) SerialUSB.print("nada");
    for (uint8_t i = 0; i < scanCount; i++) {
      SerialUSB.print("0x");
      SerialUSB.print(scanFound[i], HEX);
      SerialUSB.print(' ');
    }
  }
  SerialUSB.print(" | estado: ");
  if (oledOk) { SerialUSB.print("ACTIVA @0x"); SerialUSB.println(oledAddr, HEX); }
  else        SerialUSB.println("DESACTIVADA");
}

// Desvio en cents (1200 por octava) respecto de la nota objetivo: >0 = muy aguda
static float centsFromTarget(float hz) {
  return 1200.0f * log2f(hz / pitch::STRING_HZ[target]);
}

// Flanco de bajada del boton 2 con antirrebote por polling
static bool tuneButtonPressed() {
  static bool last = HIGH;
  static uint32_t lastChangeMs = 0;
  bool cur = digitalRead(TUNE_BUTTON_PIN);
  uint32_t now = millis();
  if (cur != last && now - lastChangeMs >= 30) {
    lastChangeMs = now;
    last = cur;
    return cur == LOW;
  }
  return false;
}

static void updateStateMachine() {
  switch (state) {
    case State::IDLE:
      if (tuneButtonPressed()) state = State::PREPARE_FOR_TUNING;
      servo.writeSpeed(0);
      break;

    case State::PREPARE_FOR_TUNING:
      showMessage("Preparando", "afinacion", MESSAGE_MS);
      servo.begin(SERVO_PIN);      // attach
      //servo.writeSpeed(0);
      resetSmoothing();
      state = State::WAITING_FOR_MEASUREMENT;
      break;

    case State::WAITING_FOR_MEASUREMENT:
      servo.writeSpeed(0);
      if (shown > 0) {             // ya hay una frecuencia en pantalla
        if (fabsf(centsFromTarget(shown)) <= TOLERANCE_CENTS) {
          servo.end();             // afinada: detach
          showMessage("Afinacion", "terminada!", MESSAGE_MS * 2);
          state = State::IDLE;
        } else {
          tuningStartMs = millis();
          state = State::TUNING;
        }
      }
      break;

    case State::TUNING: {
      // por debajo de la nota -> tensar; por encima -> aflojar
      float cents = centsFromTarget(shown);
      int8_t dir = (cents < 0) ? TENSE_DIR : -TENSE_DIR;
      int8_t speed = (fabsf(cents) > FINE_BAND_CENTS) ? TUNE_SPEED_FAST : TUNE_SPEED_FINE;
      servo.writeSpeed(dir * speed);
      if (millis() - tuningStartMs >= TUNING_MS) {
        servo.writeSpeed(0);
        resetSmoothing();          // medir de nuevo desde cero
        state = State::WAITING_FOR_MEASUREMENT;
      }
      break;
    }
  }
}

uint32_t toggle_time;
void setup() {
  SerialUSB.begin(115200);
  pinMode(PC13, OUTPUT);
  pinMode(ADC_PIN, INPUT_ANALOG);
  pinMode(PA15, INPUT);  // pista vieja del micro: entrada flotante (alta impedancia, sin pull-up)
  analogReadResolution(12);
  pitch::init(ADC_PIN);

  pinMode(BUTTON_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), onButton, CHANGE);
  pinMode(TUNE_BUTTON_PIN, INPUT_PULLUP);

  servo.begin(SERVO_PIN);
  servo.writeSpeed(50);   // MG996R rotacion continua: gira al 50% (0 = parado, negativo = sentido contrario)

  initOled();
  if (oledOk) showFrequency(-1, 0, 0, 0);
  printOledReport();

  SerialUSB.print("analogRead = ");
  SerialUSB.print(pitch::analogReadUs(), 1);
  SerialUSB.print(" us -> sobremuestreo x");
  SerialUSB.println(pitch::oversampling());
  toggle_time = millis();
}

void loop() {
  // if (millis() - lastReportMs > 5000) {
  //   lastReportMs = millis();
  //   printOledReport();
  // }

  // Boton: avanza la cuerda objetivo y muestra la nota 1 s (otra pulsacion reinicia el tiempo)
  if (buttonFlag) {
    buttonFlag = false;
    nextTarget();
    uint32_t until = millis() + SELECT_SHOW_MS;
    while ((int32_t)(millis() - until) < 0) {
      if (buttonFlag) {
        buttonFlag = false;
        nextTarget();
        until = millis() + SELECT_SHOW_MS;
      }
    }
  }

  pitch::capture(ADC_PIN);
  uint16_t amp;
  float clr;
  uint8_t clip;
  float f = pitch::detect(target, &amp, &clr, &clip);
  updateSmoothing(f);
  updateStateMachine();

  SerialUSB.print("[");
  SerialUSB.print(pitch::STRING_NAME[target]);
  SerialUSB.print("] ");
  SerialUSB.print(STATE_NAME[(uint8_t)state]);
  SerialUSB.print(" ");
  if (f > 0) {
    SerialUSB.print("Frecuencia: ");
    SerialUSB.print(f, 2);
    SerialUSB.print(" Hz");
  } else if (clip > pitch::CLIP_MAX_PCT) {
    SerialUSB.print("--- saturada ---");
  } else {
    SerialUSB.print("--- sin senal ---");
  }
  SerialUSB.print("  | fs=");
  SerialUSB.print(pitch::actualFs(), 0);
  SerialUSB.print(" mostrada=");
  SerialUSB.print(shown, 2);
  SerialUSB.print(" amp=");
  SerialUSB.print(amp);
  SerialUSB.print(" clar=");
  SerialUSB.print(clr, 2);
  SerialUSB.print(" clip=");
  SerialUSB.print(clip);
  SerialUSB.println("%");

  if (oledOk && (int32_t)(millis() - messageUntilMs) >= 0) showFrequency(shown, amp, clr, clip);
  uint32_t now = millis();

  if (now-toggle_time > 500)
  {

    SerialUSB.print("Boton ");
    SerialUSB.println(digitalRead(BUTTON_PIN));

    digitalWrite(PC13, !digitalRead(PC13));
    toggle_time = now;
    // digitalToggle(PC13);
  }
  


  

  // digitalWrite(PC13, LOW);
  // delay(500);
  // digitalWrite(PC13, HIGH);
  // delay(500);
  // digitalToggle(PC13);
}
