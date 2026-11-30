#include <Arduino.h>
#include <math.h>

constexpr int PIN_SERVO     = 18;
constexpr int PIN_PWM_LED   = 19;
constexpr int PIN_BTN_SP30  = 14;
constexpr int PIN_BTN_SP90  = 27;
constexpr int PIN_BTN_SP150 = 26;
constexpr int PIN_SW_WIND   = 25;

constexpr float PLANT_A            = 0.9f;
constexpr float PLANT_B            = 0.2f;
constexpr float DISTURBANCE_NOM    = 1.0f;
constexpr float THETA_MIN          = 0.0f;
constexpr float THETA_MAX          = 180.0f;

constexpr unsigned long SAMPLE_MS   = 200;
constexpr unsigned long DEBOUNCE_MS = 180;
constexpr int AUTO_STEP_INTERVAL    = 45;

enum LinguisticIn  { IN_MN = 0, IN_PN = 1, IN_ZE = 2, IN_PP = 3, IN_MP = 4, IN_COUNT = 5 };
enum LinguisticOut { OUT_MB = 0, OUT_B = 1, OUT_M = 2, OUT_A = 3, OUT_MA = 4, OUT_COUNT = 5 };

static const LinguisticOut RULE_TABLE[IN_COUNT][IN_COUNT] = {
  { OUT_MA, OUT_MA, OUT_MA, OUT_A,  OUT_M  },
  { OUT_MA, OUT_MA, OUT_A,  OUT_M,  OUT_B  },
  { OUT_MA, OUT_A,  OUT_M,  OUT_B,  OUT_MB },
  { OUT_A,  OUT_M,  OUT_B,  OUT_MB, OUT_MB },
  { OUT_M,  OUT_B,  OUT_MB, OUT_MB, OUT_MB }
};

static const float OUT_MF[OUT_COUNT][3] = {
  {  0.0f,   0.0f,  25.0f },
  {  0.0f,  25.0f,  50.0f },
  { 25.0f,  50.0f,  75.0f },
  { 50.0f,  75.0f, 100.0f },
  { 75.0f, 100.0f, 100.0f }
};

static inline float clampf(float val, float lo, float hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

float trimf(float x, float a, float b, float c) {
  if (x <= a) return (a == b && x == a) ? 1.0f : 0.0f;
  if (x >= c) return (b == c && x == c) ? 1.0f : 0.0f;
  if (x == b) return 1.0f;
  if (x < b)  return (b == a) ? 1.0f : (x - a) / (b - a);
  return (c == b) ? 1.0f : (c - x) / (c - b);
}

float trapmf(float x, float a, float b, float c, float d) {
  if (x <= a) return (a == b && x == a) ? 1.0f : 0.0f;
  if (x >= d) return (c == d && x == d) ? 1.0f : 0.0f;
  if (x >= b && x <= c) return 1.0f;
  if (x < b) return (b == a) ? 1.0f : (x - a) / (b - a);
  return (d == c) ? 1.0f : (d - x) / (d - c);
}

void fuzzifyError(float e, float mu[IN_COUNT]) {
  e = clampf(e, -180.0f, 180.0f);
  mu[IN_MN] = trapmf(e, -180.0f, -180.0f, -10.0f, -5.0f);
  mu[IN_PN] = trimf (e,  -10.0f,   -5.0f,   0.0f);
  mu[IN_ZE] = trimf (e,   -5.0f,    0.0f,   5.0f);
  mu[IN_PP] = trimf (e,    0.0f,    5.0f,  10.0f);
  mu[IN_MP] = trapmf(e,    5.0f,   10.0f, 180.0f, 180.0f);
}

void fuzzifyDeltaError(float de, float mu[IN_COUNT]) {
  de = clampf(de, -20.0f, 20.0f);
  mu[IN_MN] = trapmf(de, -20.0f, -20.0f, -20.0f, -10.0f);
  mu[IN_PN] = trimf (de, -20.0f, -10.0f,   0.0f);
  mu[IN_ZE] = trimf (de, -10.0f,   0.0f,  10.0f);
  mu[IN_PP] = trimf (de,   0.0f,  10.0f,  20.0f);
  mu[IN_MP] = trapmf(de,  10.0f,  20.0f,  20.0f,  20.0f);
}

float computeFuzzyPD(float erro, float deltaErro) {
  float muE[IN_COUNT];
  float muDE[IN_COUNT];
  fuzzifyError(erro, muE);
  fuzzifyDeltaError(deltaErro, muDE);

  float outStrength[OUT_COUNT] = { 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
  for (int i = 0; i < IN_COUNT; ++i) {
    if (muE[i] <= 0.0f) continue;
    for (int j = 0; j < IN_COUNT; ++j) {
      if (muDE[j] <= 0.0f) continue;
      float firing = fminf(muE[i], muDE[j]);
      LinguisticOut outSet = RULE_TABLE[i][j];
      if (firing > outStrength[outSet]) {
        outStrength[outSet] = firing;
      }
    }
  }

  constexpr int NUM_SAMPLES = 201;
  float num = 0.0f;
  float den = 0.0f;

  for (int s = 0; s < NUM_SAMPLES; ++s) {
    float u = s * 0.5f;
    float muAgg = 0.0f;

    for (int k = 0; k < OUT_COUNT; ++k) {
      if (outStrength[k] <= 0.0f) continue;
      float muSet = trimf(u, OUT_MF[k][0], OUT_MF[k][1], OUT_MF[k][2]);
      float clipped = fminf(outStrength[k], muSet);
      if (clipped > muAgg) {
        muAgg = clipped;
      }
    }

    num += u * muAgg;
    den += muAgg;
  }

  if (den <= 1e-6f) {
    return 50.0f;
  }
  return clampf(num / den, 0.0f, 100.0f);
}

constexpr int SERVO_LEDC_CH  = 0;
constexpr int SERVO_FREQ_HZ  = 50;
constexpr int SERVO_RES_BITS = 16;

void setupActuators() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_SERVO, SERVO_FREQ_HZ, SERVO_RES_BITS);
#else
  ledcSetup(SERVO_LEDC_CH, SERVO_FREQ_HZ, SERVO_RES_BITS);
  ledcAttachPin(PIN_SERVO, SERVO_LEDC_CH);
#endif
  pinMode(PIN_PWM_LED, OUTPUT);
}

void writeServoAngle(float angleDeg) {
  float clamped = clampf(angleDeg, 0.0f, 180.0f);
  float pulseUs = 544.0f + (clamped / 180.0f) * (2400.0f - 544.0f);
  uint32_t duty = (uint32_t)((pulseUs / 20000.0f) * 65535.0f);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(PIN_SERVO, duty);
#else
  ledcWrite(SERVO_LEDC_CH, duty);
#endif
}

void writeActuatorPWM(float uPercent) {
  int duty8 = (int)roundf(clampf(uPercent, 0.0f, 100.0f) * 2.55f);
  analogWrite(PIN_PWM_LED, duty8);
}

float setPoint      = 30.0f;
float theta         = 0.0f;
float erroAnterior  = 0.0f;
float uControl      = 0.0f;
float disturbance   = DISTURBANCE_NOM;
bool  manualDisturb = false;

bool  autoMode      = true;
bool  plotterMode   = false;
unsigned long stepCount      = 0;
unsigned long lastSampleTime = 0;
unsigned long lastBtnTime    = 0;

static const float AUTO_SETPOINTS[3] = { 30.0f, 90.0f, 150.0f };
int autoSpIndex = 0;

void printHelp() {
  Serial.println(F("\n=== Controle Fuzzy-PD - Painel Solar ==="));
  Serial.println(F("Comandos disponiveis:"));
  Serial.println(F("  30 | 90 | 150   -> Define Set Point (desativa modo auto)"));
  Serial.println(F("  sp <0..180>     -> Define Set Point arbitrario"));
  Serial.println(F("  d <valor>       -> Define perturbacao d em graus/passo (ex: d 1, d 0)"));
  Serial.println(F("  auto            -> Alterna ciclo automatico (30 -> 90 -> 150)"));
  Serial.println(F("  plot            -> Alterna modo Serial Plotter / Detalhado"));
  Serial.println(F("  reset           -> Reinicia theta = 0° e contador"));
  Serial.println(F("  help            -> Exibe esta ajuda\n"));
}

void setNewSetPoint(float newSp, bool disableAuto) {
  setPoint = clampf(newSp, THETA_MIN, THETA_MAX);
  if (disableAuto) {
    autoMode = false;
  }
  erroAnterior = theta - setPoint;
  if (!plotterMode) {
    Serial.print(F("[INFO] Novo Set Point: "));
    Serial.print(setPoint, 1);
    Serial.println(F(" deg"));
  }
}

void readHardwareInputs() {
  unsigned long now = millis();

  if (!manualDisturb) {
    disturbance = (digitalRead(PIN_SW_WIND) == HIGH) ? DISTURBANCE_NOM : 0.0f;
  }

  if (now - lastBtnTime < DEBOUNCE_MS) return;

  if (digitalRead(PIN_BTN_SP30) == LOW) {
    lastBtnTime = now;
    setNewSetPoint(30.0f, true);
  } else if (digitalRead(PIN_BTN_SP90) == LOW) {
    lastBtnTime = now;
    setNewSetPoint(90.0f, true);
  } else if (digitalRead(PIN_BTN_SP150) == LOW) {
    lastBtnTime = now;
    setNewSetPoint(150.0f, true);
  }
}

void readSerialCommands() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "30" || cmd == "90" || cmd == "150") {
    setNewSetPoint(cmd.toFloat(), true);
  } else if (cmd.startsWith("sp ")) {
    setNewSetPoint(cmd.substring(3).toFloat(), true);
  } else if (cmd.startsWith("d ")) {
    disturbance = cmd.substring(2).toFloat();
    manualDisturb = true;
    if (!plotterMode) {
      Serial.print(F("[INFO] Perturbacao manual d = "));
      Serial.print(disturbance, 2);
      Serial.println(F(" deg/passo"));
    }
  } else if (cmd == "auto") {
    autoMode = !autoMode;
    if (!plotterMode) {
      Serial.print(F("[INFO] Modo automatico: "));
      Serial.println(autoMode ? F("ATIVADO") : F("DESATIVADO"));
    }
  } else if (cmd == "plot") {
    plotterMode = !plotterMode;
  } else if (cmd == "reset") {
    theta = 0.0f;
    stepCount = 0;
    autoSpIndex = 0;
    manualDisturb = false;
    setNewSetPoint(30.0f, false);
    if (!plotterMode) {
      Serial.println(F("[INFO] Simulacao reiniciada."));
    }
  } else if (cmd == "help") {
    printHelp();
  }
}

void setup() {
  Serial.begin(115200);
  delay(200);

  pinMode(PIN_BTN_SP30,  INPUT_PULLUP);
  pinMode(PIN_BTN_SP90,  INPUT_PULLUP);
  pinMode(PIN_BTN_SP150, INPUT_PULLUP);
  pinMode(PIN_SW_WIND,   INPUT_PULLUP);

  setupActuators();

  erroAnterior = theta - setPoint;
  writeServoAngle(theta);
  writeActuatorPWM(0.0f);

  printHelp();
  Serial.println(F("k\tSP(deg)\tPV(deg)\tErro\tdErro\tu(%)\td(deg)"));
}

void loop() {
  readHardwareInputs();
  readSerialCommands();

  unsigned long now = millis();
  if (now - lastSampleTime < SAMPLE_MS) {
    return;
  }
  lastSampleTime = now;

  if (autoMode && stepCount > 0 && (stepCount % AUTO_STEP_INTERVAL == 0)) {
    autoSpIndex = (autoSpIndex + 1) % 3;
    setNewSetPoint(AUTO_SETPOINTS[autoSpIndex], false);
  }

  float erro = theta - setPoint;
  float deltaErro = (stepCount == 0) ? 0.0f : (erro - erroAnterior);

  uControl = computeFuzzyPD(erro, deltaErro);

  float nextTheta = PLANT_A * theta + PLANT_B * uControl - disturbance;
  nextTheta = clampf(nextTheta, THETA_MIN, THETA_MAX);

  writeServoAngle(nextTheta);
  writeActuatorPWM(uControl);

  if (plotterMode) {
    Serial.print(F("SP:"));
    Serial.print(setPoint, 2);
    Serial.print(F(",PV:"));
    Serial.print(nextTheta, 2);
    Serial.print(F(",u:"));
    Serial.print(uControl, 2);
    Serial.print(F(",Erro:"));
    Serial.println(erro, 2);
  } else {
    Serial.print(stepCount);
    Serial.print('\t');
    Serial.print(setPoint, 1);
    Serial.print('\t');
    Serial.print(nextTheta, 2);
    Serial.print('\t');
    Serial.print(erro, 2);
    Serial.print('\t');
    Serial.print(deltaErro, 2);
    Serial.print('\t');
    Serial.print(uControl, 2);
    Serial.print('\t');
    Serial.println(disturbance, 2);
  }

  erroAnterior = erro;
  theta = nextTheta;
  stepCount++;
}
