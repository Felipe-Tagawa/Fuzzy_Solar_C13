/**
 * Controle Fuzzy-PD para Orientacao de Painel Solar (ESP32 / Wokwi)
 *
 * Planta discreta: theta[k] = 0.9 * theta[k-1] + 0.2 * u[k] - d[k]
 * Organizacao conforme Secao 4.8.1: leitura, fuzzificacao, inferencia,
 * defuzzificacao, atuacao e publicacao via MQTT.
 */

#include <Arduino.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <math.h>

// ============================================================================
// Pinos de Hardware e Parametros da Planta
// ============================================================================

constexpr int PIN_SERVO     = 18;
constexpr int PIN_PWM_LED   = 19;
constexpr int PIN_BTN_SP30  = 14;
constexpr int PIN_BTN_SP90  = 27;
constexpr int PIN_BTN_SP150 = 26;
constexpr int PIN_SW_WIND   = 25;

constexpr float PLANT_A         = 0.9f;
constexpr float PLANT_B         = 0.2f;
constexpr float DISTURBANCE_NOM = 1.0f;
constexpr float THETA_MIN       = 0.0f;
constexpr float THETA_MAX       = 180.0f;

constexpr unsigned long SAMPLE_MS          = 200;
constexpr unsigned long DEBOUNCE_MS        = 180;
constexpr unsigned long MQTT_RETRY_MS      = 3000;
constexpr int           AUTO_STEP_INTERVAL = 45;

// ============================================================================
// Configuracao de Rede (Wokwi) e Broker MQTT
// ============================================================================

constexpr char WIFI_SSID[]   = "Wokwi-GUEST";
constexpr char WIFI_PASS[]   = "";
constexpr int  WIFI_CHANNEL  = 6;
constexpr char MQTT_BROKER[] = "broker.hivemq.com";
constexpr int  MQTT_PORT     = 1883;

constexpr char TOPIC_TELEMETRY[]   = "c213/fuzzy_solar_c13/telemetry";
constexpr char TOPIC_CMD_SP[]      = "c213/fuzzy_solar_c13/cmd/sp";
constexpr char TOPIC_CMD_DISTURB[] = "c213/fuzzy_solar_c13/cmd/disturbance";
constexpr char TOPIC_CMD_AUTO[]    = "c213/fuzzy_solar_c13/cmd/auto";
constexpr char TOPIC_CMD_RESET[]   = "c213/fuzzy_solar_c13/cmd/reset";

WiFiClient   wifiClient;
PubSubClient mqttClient(wifiClient);

// ============================================================================
// Conjuntos Fuzzy e Base de Regras
// ============================================================================

enum LinguisticIn  { IN_MN = 0, IN_PN = 1, IN_ZE = 2, IN_PP = 3, IN_MP = 4, IN_COUNT = 5 };
enum LinguisticOut { OUT_MB = 0, OUT_B = 1, OUT_M = 2, OUT_A = 3, OUT_MA = 4, OUT_COUNT = 5 };

// Matriz de regras (linhas: erro, colunas: variacao do erro)
static const LinguisticOut RULE_TABLE[IN_COUNT][IN_COUNT] = {
  { OUT_MA, OUT_MA, OUT_MA, OUT_A,  OUT_M  },
  { OUT_MA, OUT_MA, OUT_A,  OUT_M,  OUT_B  },
  { OUT_MA, OUT_A,  OUT_M,  OUT_B,  OUT_MB },
  { OUT_A,  OUT_M,  OUT_B,  OUT_MB, OUT_MB },
  { OUT_M,  OUT_B,  OUT_MB, OUT_MB, OUT_MB }
};

// Funcoes de pertinencia triangulares da atuacao u em [0%, 100%]
static const float OUT_MF[OUT_COUNT][3] = {
  {  0.0f,   0.0f,  25.0f },
  {  0.0f,  25.0f,  50.0f },
  { 25.0f,  50.0f,  75.0f },
  { 50.0f,  75.0f, 100.0f },
  { 75.0f, 100.0f, 100.0f }
};

// ============================================================================
// Estado da Simulacao e Controle
// ============================================================================

constexpr int SERVO_LEDC_CH  = 0;
constexpr int SERVO_FREQ_HZ  = 50;
constexpr int SERVO_RES_BITS = 16;

static const float AUTO_SETPOINTS[3] = { 30.0f, 90.0f, 150.0f };

float setPoint      = 30.0f;
float theta         = 0.0f;
float erroAnterior  = 0.0f;
float uControl      = 0.0f;
float disturbance   = DISTURBANCE_NOM;
bool  manualDisturb = false;

bool          autoMode         = true;
bool          wifiWasConnected = false;
int           autoSpIndex      = 0;
unsigned long stepCount        = 0;
unsigned long lastSampleTime   = 0;
unsigned long lastBtnTime      = 0;
unsigned long lastMqttRetryMs  = 0;

// ============================================================================
// Utilitarios Matematicos e Funcoes de Pertinencia
// ============================================================================

static inline float clampf(float val, float lo, float hi) {
  if (val < lo) return lo;
  if (val > hi) return hi;
  return val;
}

// Funcao de pertinencia triangular definida por (a, b, c).
float trimf(float x, float a, float b, float c) {
  if (x <= a) return (a == b && x == a) ? 1.0f : 0.0f;
  if (x >= c) return (b == c && x == c) ? 1.0f : 0.0f;
  if (x == b) return 1.0f;
  if (x < b)  return (b == a) ? 1.0f : (x - a) / (b - a);
  return (c == b) ? 1.0f : (c - x) / (c - b);
}

// Funcao de pertinencia trapezoidal definida por (a, b, c, d).
float trapmf(float x, float a, float b, float c, float d) {
  if (x <= a) return (a == b && x == a) ? 1.0f : 0.0f;
  if (x >= d) return (c == d && x == d) ? 1.0f : 0.0f;
  if (x >= b && x <= c) return 1.0f;
  if (x < b) return (b == a) ? 1.0f : (x - a) / (b - a);
  return (d == c) ? 1.0f : (d - x) / (d - c);
}

// ============================================================================
// Etapa 2: Fuzzificacao
// ============================================================================

// Calcula os graus de pertinencia do erro no universo [-180, +180] graus.
void fuzzifyError(float e, float mu[IN_COUNT]) {
  e = clampf(e, -180.0f, 180.0f);
  mu[IN_MN] = trapmf(e, -180.0f, -180.0f, -10.0f, -5.0f);
  mu[IN_PN] = trimf (e,  -10.0f,   -5.0f,   0.0f);
  mu[IN_ZE] = trimf (e,   -5.0f,    0.0f,   5.0f);
  mu[IN_PP] = trimf (e,    0.0f,    5.0f,  10.0f);
  mu[IN_MP] = trapmf(e,    5.0f,   10.0f, 180.0f, 180.0f);
}

// Calcula os graus de pertinencia da variacao do erro no universo [-20, +20] graus.
void fuzzifyDeltaError(float de, float mu[IN_COUNT]) {
  de = clampf(de, -20.0f, 20.0f);
  mu[IN_MN] = trapmf(de, -20.0f, -20.0f, -20.0f, -10.0f);
  mu[IN_PN] = trimf (de, -20.0f, -10.0f,   0.0f);
  mu[IN_ZE] = trimf (de, -10.0f,   0.0f,  10.0f);
  mu[IN_PP] = trimf (de,   0.0f,  10.0f,  20.0f);
  mu[IN_MP] = trapmf(de,  10.0f,  20.0f,  20.0f,  20.0f);
}

// Fuzzifica as duas entradas do controlador Fuzzy-PD.
void fuzzifyInputs(float erro, float deltaErro, float muE[IN_COUNT], float muDE[IN_COUNT]) {
  fuzzifyError(erro, muE);
  fuzzifyDeltaError(deltaErro, muDE);
}

// ============================================================================
// Etapa 3: Inferencia (Mamdani: MIN para E, MAX para agregacao)
// ============================================================================

// Avalia a base de regras 5x5 e determina a forca de disparo de cada conjunto de saida.
void inferFuzzyRules(const float muE[IN_COUNT], const float muDE[IN_COUNT], float outStrength[OUT_COUNT]) {
  for (int k = 0; k < OUT_COUNT; ++k) {
    outStrength[k] = 0.0f;
  }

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
}

// ============================================================================
// Etapa 4: Defuzzificacao (Centroide)
// ============================================================================

// Converte os conjuntos fuzzy de saida agregados em um sinal numerico u em [0%, 100%].
float defuzzifyCentroid(const float outStrength[OUT_COUNT]) {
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

// ============================================================================
// Etapa 5: Planta Simulada e Atuacao
// ============================================================================

// Configura o PWM do servo motor (50 Hz, 16 bits) e o pino do LED indicador.
void setupActuators() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttach(PIN_SERVO, SERVO_FREQ_HZ, SERVO_RES_BITS);
#else
  ledcSetup(SERVO_LEDC_CH, SERVO_FREQ_HZ, SERVO_RES_BITS);
  ledcAttachPin(PIN_SERVO, SERVO_LEDC_CH);
#endif
  pinMode(PIN_PWM_LED, OUTPUT);
}

// Atualiza o angulo do servo motor proporcionalmente a theta em [0, 180] graus.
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

// Atualiza o brilho do LED indicador proporcionalmente a atuacao u em [0%, 100%].
void writeActuatorPWM(float uPercent) {
  int duty8 = (int)roundf(clampf(uPercent, 0.0f, 100.0f) * 2.55f);
  analogWrite(PIN_PWM_LED, duty8);
}

// Avanca um passo da equacao discretizada da planta com saturacao fisica.
float stepPlant(float currentTheta, float uPercent, float d) {
  float nextTheta = PLANT_A * currentTheta + PLANT_B * uPercent - d;
  return clampf(nextTheta, THETA_MIN, THETA_MAX);
}

// Aplica os comandos nos atuadores fisicos/simulados.
void applyActuation(float uPercent, float angleDeg) {
  writeServoAngle(angleDeg);
  writeActuatorPWM(uPercent);
}

// ============================================================================
// Controle de Estado e Conectividade MQTT
// ============================================================================

// Atualiza o set point de referencia e realinha o erro anterior para evitar pico em deltaErro.
void setNewSetPoint(float newSp, bool disableAuto) {
  setPoint = clampf(newSp, THETA_MIN, THETA_MAX);
  if (disableAuto) {
    autoMode = false;
  }
  erroAnterior = theta - setPoint;
  Serial.print(F("[INFO] Novo Set Point: "));
  Serial.print(setPoint, 1);
  Serial.println(F(" deg"));
}

// Reinicia as variaveis de estado da simulacao para a condicao inicial.
void resetSimulation() {
  theta = 0.0f;
  stepCount = 0;
  autoSpIndex = 0;
  manualDisturb = false;
  setNewSetPoint(30.0f, false);
  Serial.println(F("[INFO] Simulacao reiniciada."));
}

// Conecta o ESP32 a rede Wi-Fi virtual do Wokwi (canal 6 evita varredura lenta).
void setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS, WIFI_CHANNEL);

  Serial.print(F("[WiFi] Conectando em "));
  Serial.print(WIFI_SSID);
  unsigned long startMs = millis();
  while (WiFi.status() != WL_CONNECTED && (millis() - startMs < 15000)) {
    delay(250);
    Serial.print('.');
  }

  if (WiFi.status() == WL_CONNECTED) {
    wifiWasConnected = true;
    Serial.print(F("\n[WiFi] Conectado. IP: "));
    Serial.println(WiFi.localIP());
  } else {
    Serial.println(F("\n[WiFi] Ainda conectando em segundo plano (modo offline temporario)."));
  }
}

// Processa comandos recebidos do dashboard via topicos MQTT.
void mqttCallback(char* topic, byte* payload, unsigned int length) {
  String msg;
  msg.reserve(length + 1);
  for (unsigned int i = 0; i < length; ++i) {
    msg += (char)payload[i];
  }
  msg.trim();
  msg.toLowerCase();

  String t(topic);
  if (t == TOPIC_CMD_SP) {
    setNewSetPoint(msg.toFloat(), true);
  } else if (t == TOPIC_CMD_DISTURB) {
    disturbance = msg.toFloat();
    manualDisturb = true;
    Serial.print(F("[MQTT] Perturbacao d = "));
    Serial.print(disturbance, 2);
    Serial.println(F(" deg/passo"));
  } else if (t == TOPIC_CMD_AUTO) {
    if (msg == "toggle") {
      autoMode = !autoMode;
    } else {
      autoMode = (msg == "1" || msg == "true" || msg == "on");
    }
    Serial.print(F("[MQTT] Modo automatico: "));
    Serial.println(autoMode ? F("ATIVADO") : F("DESATIVADO"));
  } else if (t == TOPIC_CMD_RESET) {
    resetSimulation();
  }
}

// Mantem a conexao MQTT ativa com reconexao nao-bloqueante e assina os topicos de comando.
void maintainMqttConnection() {
  if (WiFi.status() != WL_CONNECTED) {
    wifiWasConnected = false;
    return;
  }

  if (!wifiWasConnected) {
    wifiWasConnected = true;
    Serial.print(F("[WiFi] Conectado. IP: "));
    Serial.println(WiFi.localIP());
  }

  if (mqttClient.connected()) {
    mqttClient.loop();
    return;
  }

  unsigned long now = millis();
  if (now - lastMqttRetryMs < MQTT_RETRY_MS) return;
  lastMqttRetryMs = now;

  String clientId = "FuzzySolarC13-" + String((uint32_t)random(0xffff), HEX);
  if (mqttClient.connect(clientId.c_str())) {
    mqttClient.subscribe(TOPIC_CMD_SP);
    mqttClient.subscribe(TOPIC_CMD_DISTURB);
    mqttClient.subscribe(TOPIC_CMD_AUTO);
    mqttClient.subscribe(TOPIC_CMD_RESET);
    Serial.print(F("[MQTT] Conectado ao broker "));
    Serial.println(MQTT_BROKER);
  }
}

// ============================================================================
// Etapa 1: Leitura de Entradas (Hardware e MQTT)
// ============================================================================

// Le a chave de perturbacao e os botoes fisicos de selecao de set point com debounce.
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

// Agrupa todas as leituras externas da malha de controle.
void readInputs() {
  readHardwareInputs();
  maintainMqttConnection();
}

// ============================================================================
// Etapa 6: Publicacao (Logs Serial e MQTT)
// ============================================================================

// Publica a telemetria atual no Monitor Serial e no broker MQTT em formato JSON.
void publishTelemetry(unsigned long k, float sp, float pv, float erro,
                      float deltaErro, float u, float d) {
  Serial.print(k);
  Serial.print('\t');
  Serial.print(sp, 1);
  Serial.print('\t');
  Serial.print(pv, 2);
  Serial.print('\t');
  Serial.print(erro, 2);
  Serial.print('\t');
  Serial.print(deltaErro, 2);
  Serial.print('\t');
  Serial.print(u, 2);
  Serial.print('\t');
  Serial.println(d, 2);

  if (!mqttClient.connected()) return;

  char payload[160];
  snprintf(
    payload,
    sizeof(payload),
    "{\"k\":%lu,\"sp\":%.2f,\"pv\":%.2f,\"err\":%.2f,\"derr\":%.2f,\"u\":%.2f,\"d\":%.2f,\"auto\":%d}",
    k, sp, pv, erro, deltaErro, u, d, autoMode ? 1 : 0
  );
  mqttClient.publish(TOPIC_TELEMETRY, payload);
}

// ============================================================================
// Setup e Loop Principal
// ============================================================================

void setup() {
  Serial.begin(115200);
  delay(200);
  randomSeed(micros());

  pinMode(PIN_BTN_SP30,  INPUT_PULLUP);
  pinMode(PIN_BTN_SP90,  INPUT_PULLUP);
  pinMode(PIN_BTN_SP150, INPUT_PULLUP);
  pinMode(PIN_SW_WIND,   INPUT_PULLUP);

  setupActuators();
  setupWiFi();

  mqttClient.setServer(MQTT_BROKER, MQTT_PORT);
  mqttClient.setBufferSize(256);
  mqttClient.setCallback(mqttCallback);

  erroAnterior = theta - setPoint;
  applyActuation(0.0f, theta);

  Serial.println(F("k\tSP(deg)\tPV(deg)\tErro\tdErro\tu(%)\td(deg)"));
}

void loop() {
  // 1. Leitura de botoes e comandos MQTT
  readInputs();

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

  // 2. Fuzzificacao
  float muE[IN_COUNT];
  float muDE[IN_COUNT];
  fuzzifyInputs(erro, deltaErro, muE, muDE);

  // 3. Inferencia
  float outStrength[OUT_COUNT];
  inferFuzzyRules(muE, muDE, outStrength);

  // 4. Defuzzificacao
  uControl = defuzzifyCentroid(outStrength);

  // 5. Planta simulada e atuacao
  float nextTheta = stepPlant(theta, uControl, disturbance);
  applyActuation(uControl, nextTheta);

  // 6. Publicacao (MQTT)
  publishTelemetry(stepCount, setPoint, nextTheta, erro, deltaErro, uControl, disturbance);

  erroAnterior = erro;
  theta = nextTheta;
  stepCount++;
}
