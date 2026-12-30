#include <Wire.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include <Preferences.h>
#include <math.h>

// ---------------- 1. BLE UART NORDIC ----------------
#define SERVICE_UUID           "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_RX "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define CHARACTERISTIC_UUID_TX "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

BLEServer *pServer;
BLECharacteristic *pTxCharacteristic;
BLECharacteristic *pRxCharacteristic;
volatile bool dispositivoConectado = false;
volatile bool desconexionPendiente = false;

String colaCmd[8];
volatile uint8_t qH = 0, qT = 0;
String rxBuffer = "";

class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer* s) { dispositivoConectado = true; }
  void onDisconnect(BLEServer* s) {
    dispositivoConectado = false;
    desconexionPendiente = true;
    s->getAdvertising()->start();
  }
};

class RxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *c) {
    auto v = c->getValue();
    for (size_t i = 0; i < v.length(); i++) {
      char ch = v[i];
      if (ch == '\n' || ch == '\r') {
        if (rxBuffer.length() > 0) {
          uint8_t n = (qH + 1) & 7;
          if (n != qT) { colaCmd[qH] = rxBuffer; qH = n; }
          rxBuffer = "";
        }
      } else if (rxBuffer.length() < 100) rxBuffer += ch;
      else rxBuffer = "";
    }
  }
};

// ---------------- 2. MAPA DE PINES (SIN CAMBIOS) ----------------
const int I2C_SDA = 8;
const int I2C_SCL = 9;

const int PWMA = 4, AIN1 = 5, AIN2 = 6;
const int PWMB = 15, BIN1 = 16, BIN2 = 17;

const int ENC_A_C1 = 10;
const int ENC_A_C2 = 11;
const int ENC_B_C1 = 12;
const int ENC_B_C2 = 13;

const int PIN_BUZZER   = 14;
const int LED_VERDE    = 21;
const int LED_AMARILLO = 38;
const int LED_ROJO     = 39;

// ---------------- 3. PARAMETROS DEL CONTROL ----------------
const uint32_t LOOP_US = 5000;        // 200 Hz (Ts << constante de tiempo del pendulo)
const float DT_MAX     = 0.02f;       // si un ciclo se atrasa, no integrar mas de 20 ms

float Kp = 18.0f, Ki = 0.0f, Kd = 0.8f;   // unidades: PWM/°, PWM/(°·s), PWM/(°/s)
float referencia = 0.0f;                  // angulo de equilibrio fino (°), desde la app

float Kp_pos = 0.0f;                  // ganancia de posicion (Kx)
float Kd_vel = 0.0f;                  // ganancia de velocidad (Kv)
float Kp_yaw = 0.0f;

const int   PWM_MINIMO    = 20;                    // zona muerta de los motores
const float U_MAX         = 255.0f - PWM_MINIMO;   // saturacion de la salida
const float UI_MAX        = 120.0f;                // limite de la accion integral (anti-windup)
const float ANGULO_ARMADO = 15.0f;                 // solo arma cerca del equilibrio
const float ANGULO_CAIDA  = 45.0f;                 // corta motores si se pasa
const unsigned long TX_MS = 40;                    // telemetria cada 40 ms

// ---------------- 4. ORIENTACION DEL MPU6050 ----------------
// U = eje "arriba" (gravedad con el robot en equilibrio)
// V = eje "adelante" (hacia donde se inclina en CAL,FWD)
// W = V x U = eje de cabeceo para el giroscopio
float U[3] = {0, 0, -1};
float V[3] = {0, 1, 0};
float W[3] = {-1, 0, 0};
float gyroBias[3] = {0, 0, 0};

// ---------------- 5. KALMAN ----------------
float Q_angle = 0.001f;
float Q_bias = 0.003f;
float R_measure = 0.5f;
float angle_kalman = 0.0f;
float bias = 0.0f;
float rate_kalman = 0.0f;              // velocidad angular corregida (°/s)
float P[2][2] = {{0, 0}, {0, 0}};

// ---------------- 6. VARIABLES GLOBALES ----------------
float angle_raw = 0, acc_norm = 1;
float error_actual = 0, integral = 0, variacion_error = 0;
float uP = 0, uI = 0, uD = 0, uTotal = 0;
float rate_filtrada = 0;

const float TAU_D = 0.008f;

volatile long pulsos_A = 0;
volatile long pulsos_B = 0;
long pos_anterior = 0;
float vel_lineal = 0;

uint32_t tiempo_anterior = 0;
float loop_hz = 0;
unsigned long timer_alerta = 0;
unsigned long ultimoTx = 0;
unsigned long errores_i2c = 0;
int fallos_seguidos = 0;
bool estado_caido = false;
bool mpu_conectado = true;
bool motores_habilitados = false;

Preferences prefs;

// Prototipos de funciones definidas mas abajo
void moverMotoresDiferencial(float uA, float uB);
void detenerMotores();
void gestionarAlertas(bool caido, bool error_sensor, bool armado);
float actualizarKalman(float newAngle, float newRate, float dt, bool usarAcel);
void enviarBLE(const char* s, bool porSerial);
void enviarBLE(const char* s);
void procesarCola();
void processCommand(String cmd);
void guardarConfiguracion();
void cargarConfiguracion();

// ---------------- 7. ENCODERS ----------------
void IRAM_ATTR isrEncoderA() {
  if (digitalRead(ENC_A_C2) == HIGH) pulsos_A++;
  else pulsos_A--;
}
void IRAM_ATTR isrEncoderB() {
  if (digitalRead(ENC_B_C2) == HIGH) pulsos_B--;
  else pulsos_B++;
}

// ---------------- 8. VECTORES ----------------
float punto(const float a[3], const float b[3]) { return a[0]*b[0] + a[1]*b[1] + a[2]*b[2]; }
void cruz(const float a[3], const float b[3], float c[3]) {
  c[0] = a[1]*b[2] - a[2]*b[1];
  c[1] = a[2]*b[0] - a[0]*b[2];
  c[2] = a[0]*b[1] - a[1]*b[0];
}
float normalizar(float x[3]) {
  float n = sqrtf(punto(x, x));
  if (n > 1e-6f) for (int i = 0; i < 3; i++) x[i] /= n;
  return n;
}
void ortonormalizar() {
  normalizar(U);
  float d = punto(V, U);
  for (int i = 0; i < 3; i++) V[i] -= d * U[i];
  if (normalizar(V) < 0.3f) {
    int k = 0;
    for (int i = 1; i < 3; i++) if (fabsf(U[i]) < fabsf(U[k])) k = i;
    float e[3] = {0, 0, 0}; e[k] = 1;
    d = punto(e, U);
    for (int i = 0; i < 3; i++) V[i] = e[i] - d * U[i];
    normalizar(V);
  }
  cruz(V, U, W);
}

// ---------------- 9. MPU6050 ----------------
bool escribirReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(0x68);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

bool iniciarMPU() {
  bool ok = escribirReg(0x6B, 0x00);
  delay(50);
  ok &= escribirReg(0x1A, 0x03);
  ok &= escribirReg(0x1B, 0x00);
  ok &= escribirReg(0x1C, 0x00);
  return ok;
}

bool leerMPU(float a[3], float g[3]) {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(0x68, 14, true) != 14) return false;
  uint8_t b[14];
  for (int i = 0; i < 14; i++) b[i] = Wire.read();
  for (int i = 0; i < 3; i++) {
    a[i] = (int16_t)((b[2*i] << 8) | b[2*i + 1]) / 16384.0f;
    g[i] = (int16_t)((b[8 + 2*i] << 8) | b[9 + 2*i]) / 131.0f;
  }
  return true;
}

float anguloAcel(const float a[3]) { return atan2f(punto(a, V), punto(a, U)) * RAD_TO_DEG; }

float velCabeceo(const float g[3]) {
  float gc[3] = { g[0] - gyroBias[0], g[1] - gyroBias[1], g[2] - gyroBias[2] };
  return punto(gc, W);
}

bool promediar(float am[3], float gm[3], int n) {
  for (int i = 0; i < 3; i++) { am[i] = 0; gm[i] = 0; }
  int ok = 0;
  for (int k = 0; k < n; k++) {
    float a[3], g[3];
    if (leerMPU(a, g)) {
      for (int i = 0; i < 3; i++) { am[i] += a[i]; gm[i] += g[i]; }
      ok++;
    }
    if (k % 25 == 0) digitalWrite(LED_AMARILLO, !digitalRead(LED_AMARILLO));
    delay(5);
  }
  if (ok < n * 8 / 10) return false;
  for (int i = 0; i < 3; i++) { am[i] /= ok; gm[i] /= ok; }
  return true;
}

void reiniciarFiltro() {
  float a[3], g[3];
  if (leerMPU(a, g)) angle_kalman = anguloAcel(a);
  bias = 0;
  P[0][0] = P[0][1] = P[1][0] = P[1][1] = 0;
  integral = 0;
}

// ---------------- 10. SETUP ----------------
void setup() {
  Serial.begin(115200);

  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(LED_VERDE, OUTPUT);
  pinMode(LED_AMARILLO, OUTPUT);
  pinMode(LED_ROJO, OUTPUT);
  digitalWrite(LED_VERDE, LOW);
  digitalWrite(LED_AMARILLO, HIGH);
  digitalWrite(LED_ROJO, LOW);

  pinMode(AIN1, OUTPUT); pinMode(AIN2, OUTPUT); pinMode(PWMA, OUTPUT);
  pinMode(BIN1, OUTPUT); pinMode(BIN2, OUTPUT); pinMode(PWMB, OUTPUT);
  detenerMotores();

  // PWM a 20 kHz (ESP32 core 3.x por pin)
  analogWriteFrequency(PWMA, 20000);
  analogWriteFrequency(PWMB, 20000);
  // Si usas ESP32 core 2.x, usa en su lugar: analogWriteFrequency(20000);

  pinMode(ENC_A_C1, INPUT_PULLUP);
  pinMode(ENC_A_C2, INPUT_PULLUP);
  pinMode(ENC_B_C1, INPUT_PULLUP);
  pinMode(ENC_B_C2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A_C1), isrEncoderA, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_B_C1), isrEncoderB, RISING);

  prefs.begin("balancinC", false);
  cargarConfiguracion();

  BLEDevice::init("RobotBalancin_S3");
  BLEDevice::setMTU(185);
  pServer = BLEDevice::createServer();
  pServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pServer->createService(SERVICE_UUID);
  pTxCharacteristic = pService->createCharacteristic(
      CHARACTERISTIC_UUID_TX, BLECharacteristic::PROPERTY_NOTIFY);
  pTxCharacteristic->addDescriptor(new BLE2902());
  pRxCharacteristic = pService->createCharacteristic(
      CHARACTERISTIC_UUID_RX,
      BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
  pRxCharacteristic->setCallbacks(new RxCallbacks());
  pService->start();
  pServer->getAdvertising()->start();

  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(400000);
  mpu_conectado = iniciarMPU();

  if (mpu_conectado) {
    float am[3], gm[3];
    if (promediar(am, gm, 200)) for (int i = 0; i < 3; i++) gyroBias[i] = gm[i];
    else mpu_conectado = false;
    digitalWrite(LED_AMARILLO, LOW);
    reiniciarFiltro();
  }

  noInterrupts(); pulsos_A = 0; pulsos_B = 0; interrupts();
  tiempo_anterior = micros();
}

// ---------------- 11. BUCLE PRINCIPAL ----------------
void loop() {
  procesarCola();

  if (desconexionPendiente) {
    desconexionPendiente = false;
    motores_habilitados = false;
    detenerMotores();
  }

  if (!mpu_conectado) {
    motores_habilitados = false;
    detenerMotores();
    gestionarAlertas(true, true, false);
    return;
  }

  uint32_t ahora = micros();
  if (ahora - tiempo_anterior < LOOP_US) return;
  float dt = (ahora - tiempo_anterior) * 1e-6f;
  tiempo_anterior = ahora;
  if (dt > DT_MAX) dt = DT_MAX;
  loop_hz += 0.02f * (1.0f / dt - loop_hz);

  // --- Sensor ---
  float a[3], g[3];
  if (!leerMPU(a, g)) {
    errores_i2c++;
    if (++fallos_seguidos > 20 && motores_habilitados) {
      motores_habilitados = false;
      detenerMotores();
      enviarBLE("ERR,I2C\n");
    }
    return;
  }
  fallos_seguidos = 0;

  acc_norm  = sqrtf(punto(a, a));
  angle_raw = anguloAcel(a);
  bool acel_confiable = fabsf(acc_norm - 1.0f) < 0.15f;
  angle_kalman = actualizarKalman(angle_raw, velCabeceo(g), dt, acel_confiable);

  // --- Encoders ---
  noInterrupts();
  long encA = pulsos_A;
  long encB = pulsos_B;
  interrupts();
  long pos_actual = (encA + encB) / 2;
  float vel_inst = (pos_actual - pos_anterior) / dt;
  pos_anterior = pos_actual;
  vel_lineal += 0.1f * (vel_inst - vel_lineal);

  // --- PID continuo + lazo de velocidad/posicion ---
  float correccion_angulo = constrain((Kp_pos * pos_actual) + (Kd_vel * vel_lineal * 0.01f), -5.0f, 5.0f);
  float setpoint = referencia - correccion_angulo;

  error_actual    = setpoint - angle_kalman;
  rate_filtrada  += (dt / (TAU_D + dt)) * (rate_kalman - rate_filtrada);
  variacion_error = -rate_filtrada;

  uP = Kp * error_actual;
  uD = Kd * variacion_error;

  if (motores_habilitados) {
    float uPrev = uP + Ki * integral + uD;
    bool saturado = fabsf(uPrev) >= U_MAX;
    bool empuja_mas = (uPrev > 0) == (error_actual > 0);
    if (!(saturado && empuja_mas)) integral += error_actual * dt;
    if (Ki > 0.0f) integral = constrain(integral, -UI_MAX / Ki, UI_MAX / Ki);
  } else {
    integral = 0;
  }
  uI = Ki * integral;
  uTotal = constrain(uP + uI + uD, -U_MAX, U_MAX);

  float u_yaw = constrain(Kp_yaw * (encA - encB), -40.0f, 40.0f);

  if (motores_habilitados && fabsf(angle_kalman) > ANGULO_CAIDA) {
    motores_habilitados = false;
    estado_caido = true;
    detenerMotores();
    integral = 0;
  }

  if (motores_habilitados) moverMotoresDiferencial(-uTotal - u_yaw, -uTotal + u_yaw);
  else detenerMotores();

  gestionarAlertas(estado_caido, false, motores_habilitados);

  // --- Telemetria ---
  if (dispositivoConectado && millis() - ultimoTx >= TX_MS) {
    ultimoTx = millis();
    int estado = estado_caido ? 2 : (motores_habilitados ? 1 : 0);
    char buffer[240];
    snprintf(buffer, sizeof(buffer),
             "DATA,%lu,%.0f,%d,%.2f,%.2f,%.2f,%.2f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,%ld,%.1f,%ld,%ld,%.3f,%.3f,%.3f,%.3f,%lu,%.4f,%.3f\n",
             millis(), loop_hz, estado,
             angle_raw, angle_kalman, referencia, error_actual, integral,
             variacion_error, uP, uI, uD, uTotal, pos_actual, vel_lineal,
             encA, encB, Kp, Ki, Kd, acc_norm, errores_i2c, Kp_pos, Kd_vel);
    enviarBLE(buffer, false);
  }
}

// ---------------- 12. COMANDOS BLE ----------------
void enviarBLE(const char* s, bool porSerial) {
  if (porSerial) Serial.print(s);
  if (!dispositivoConectado) return;
  int mtu = pServer->getPeerMTU(pServer->getConnId());
  int chunk = constrain(mtu - 3, 20, 180);
  int len = strlen(s);
  for (int i = 0; i < len; i += chunk) {
    int n = min(chunk, len - i);
    pTxCharacteristic->setValue((uint8_t*)(s + i), n);
    pTxCharacteristic->notify();
    if (i + chunk < len) delay(3);
  }
}
void enviarBLE(const char* s) { enviarBLE(s, true); }

void procesarCola() {
  while (qT != qH) {
    String c = colaCmd[qT];
    qT = (qT + 1) & 7;
    processCommand(c);
  }
}

void reiniciarControlador() {
  integral = 0;
  noInterrupts(); pulsos_A = 0; pulsos_B = 0; interrupts();
  pos_anterior = 0;
  vel_lineal = 0;
}

void enviarConfig() {
  char b[200];
  snprintf(b, sizeof(b), "CFG,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n",
           Kp, Ki, Kd, referencia, U[0], U[1], U[2], V[0], V[1], V[2]);
  enviarBLE(b);
}

void enviarIMU() {
  float a[3], g[3];
  if (!leerMPU(a, g)) { enviarBLE("ERR,IMU,I2C\n"); return; }
  char b[160];
  snprintf(b, sizeof(b), "IMU,%.3f,%.3f,%.3f,%.1f,%.1f,%.1f,%.3f,%.2f\n",
           a[0], a[1], a[2], g[0] - gyroBias[0], g[1] - gyroBias[1], g[2] - gyroBias[2],
           sqrtf(punto(a, a)), anguloAcel(a));
  enviarBLE(b);
}

void calibrarArriba() {
  float am[3], gm[3];
  if (!promediar(am, gm, 200)) { enviarBLE("ERR,CAL,I2C\n"); return; }
  float n = sqrtf(punto(am, am));
  if (n < 0.85f || n > 1.15f) { enviarBLE("ERR,CAL,MOVIDO\n"); return; }
  for (int i = 0; i < 3; i++) { U[i] = am[i] / n; gyroBias[i] = gm[i]; }
  ortonormalizar();
  reiniciarFiltro();
  char b[80];
  snprintf(b, sizeof(b), "ACK,CAL,UP,%.3f,%.3f,%.3f\n", U[0], U[1], U[2]);
  enviarBLE(b);
}

void calibrarAdelante() {
  float am[3], gm[3];
  if (!promediar(am, gm, 200)) { enviarBLE("ERR,CAL,I2C\n"); return; }
  float n = sqrtf(punto(am, am));
  if (n < 0.85f || n > 1.15f) { enviarBLE("ERR,CAL,MOVIDO\n"); return; }
  for (int i = 0; i < 3; i++) am[i] /= n;
  float d = punto(am, U);
  float t[3];
  for (int i = 0; i < 3; i++) t[i] = am[i] - d * U[i];
  float nt = normalizar(t);
  if (nt < 0.25f) { enviarBLE("ERR,CAL,INCLINA_MAS\n"); return; }
  for (int i = 0; i < 3; i++) V[i] = t[i];
  cruz(V, U, W);
  reiniciarFiltro();
  char b[80];
  snprintf(b, sizeof(b), "ACK,CAL,FWD,%.1f\n", atan2f(nt, d) * RAD_TO_DEG);
  enviarBLE(b);
}

void processCommand(String cmd) {
  cmd.trim();

  if (cmd == "ARM") {
    if (!mpu_conectado) { enviarBLE("ERR,ARM,MPU\n"); return; }
    if (fabsf(angle_kalman - referencia) > ANGULO_ARMADO) { enviarBLE("ERR,ARM,ANGULO\n"); return; }
    estado_caido = false;
    reiniciarControlador();
    motores_habilitados = true;
    enviarBLE("ACK,ARM\n");
  }
  else if (cmd == "STOP") {
    motores_habilitados = false;
    detenerMotores();
    enviarBLE("ACK,STOP\n");
  }
  else if (cmd == "CAL,UP" || cmd == "CAL,FWD") {
    motores_habilitados = false;
    detenerMotores();
    if (cmd == "CAL,UP") calibrarArriba(); else calibrarAdelante();
    tiempo_anterior = micros();
  }
  else if (cmd == "IMU")  { enviarIMU(); }
  else if (cmd == "SAVE") { guardarConfiguracion(); enviarBLE("ACK,SAVE\n"); }
  else if (cmd == "LOAD") { cargarConfiguracion(); reiniciarFiltro(); enviarBLE("ACK,LOAD\n"); enviarConfig(); }
  else if (cmd == "GET")  { enviarConfig(); }
  else if (cmd == "ZERO") { reiniciarControlador(); enviarBLE("ACK,ZERO\n"); }
  else if (cmd == "PING") { enviarBLE("PONG\n"); }
  else if (cmd.startsWith("REF,")) {
    float r = cmd.substring(4).toFloat();
    if (r < -15.0f || r > 15.0f) { enviarBLE("ERR,REF,RANGE\n"); return; }
    referencia = r;
    enviarBLE("ACK,REF\n");
  }
  else if (cmd.startsWith("POS,")) {
    int c = cmd.indexOf(',', 4);
    if (c < 0) { enviarBLE("ERR,POS,FORMATO\n"); return; }
    Kp_pos = cmd.substring(4, c).toFloat();
    Kd_vel = cmd.substring(c + 1).toFloat();
    enviarBLE("ACK,POS\n");
  }
  else if (cmd.startsWith("PID,")) {
    char buf[100];
    cmd.toCharArray(buf, sizeof(buf));
    float v[3]; int n = 0;
    char *save;
    char *tok = strtok_r(buf, ",", &save);
    while (n < 3 && (tok = strtok_r(NULL, ",", &save)) != NULL) v[n++] = atof(tok);
    if (n != 3) { enviarBLE("ERR,PID,FORMATO\n"); return; }
    if (!(v[0] >= 0 && v[0] <= 500 && v[1] >= 0 && v[1] <= 500 && v[2] >= 0 && v[2] <= 100)) {
      enviarBLE("ERR,PID,RANGE\n"); return;
    }
    Kp = v[0]; Ki = v[1]; Kd = v[2];
    integral = 0;
    enviarBLE("ACK,PID\n");
  }
  else enviarBLE("ERR,CMD\n");
}

// ---------------- 13. MEMORIA PERMANENTE ----------------
void guardarConfiguracion() {
  prefs.putFloat("kp", Kp); prefs.putFloat("ki", Ki); prefs.putFloat("kd", Kd);
  prefs.putFloat("kpos", Kp_pos); prefs.putFloat("kvel", Kd_vel);
  prefs.putFloat("ref", referencia);
  prefs.putFloat("u0", U[0]); prefs.putFloat("u1", U[1]); prefs.putFloat("u2", U[2]);
  prefs.putFloat("v0", V[0]); prefs.putFloat("v1", V[1]); prefs.putFloat("v2", V[2]);
  prefs.putFloat("kx", Kp_pos); prefs.putFloat("kv", Kd_vel);
}

void cargarConfiguracion() {
  Kp_pos = prefs.getFloat("kx", 0.0f); Kd_vel = prefs.getFloat("kv", 0.0f);
  Kp = prefs.getFloat("kp", 18.0f); Ki = prefs.getFloat("ki", 0.0f); Kd = prefs.getFloat("kd", 0.8f);
  Kp_pos = prefs.getFloat("kpos", 0.0f); Kd_vel = prefs.getFloat("kvel", 0.0f);
  referencia = prefs.getFloat("ref", 0.0f);
  U[0] = prefs.getFloat("u0", 0); U[1] = prefs.getFloat("u1", 0); U[2] = prefs.getFloat("u2", -1);
  V[0] = prefs.getFloat("v0", 0); V[1] = prefs.getFloat("v1", 1); V[2] = prefs.getFloat("v2", 0);
  ortonormalizar();
}

// ---------------- 14. KALMAN, MOTORES, ALERTAS ----------------
float actualizarKalman(float newAngle, float newRate, float dt, bool usarAcel) {
  rate_kalman = newRate - bias;
  angle_kalman += dt * rate_kalman;

  P[0][0] += dt * (dt * P[1][1] - P[0][1] - P[1][0] + Q_angle);
  P[0][1] -= dt * P[1][1];
  P[1][0] -= dt * P[1][1];
  P[1][1] += Q_bias * dt;

  if (!usarAcel) return angle_kalman;

  float S = P[0][0] + R_measure;
  float K[2] = { P[0][0] / S, P[1][0] / S };

  float y = newAngle - angle_kalman;
  angle_kalman += K[0] * y;
  bias += K[1] * y;

  float P00_temp = P[0][0], P01_temp = P[0][1];
  P[0][0] -= K[0] * P00_temp;
  P[0][1] -= K[0] * P01_temp;
  P[1][0] -= K[1] * P00_temp;
  P[1][1] -= K[1] * P01_temp;

  return angle_kalman;
}

int pwmDesdeU(float u) {
  float a = fabsf(u);
  float comp = PWM_MINIMO * constrain(a / 10.0f, 0.0f, 1.0f);
  return constrain((int)(a + comp), 0, 255);
}

void moverMotoresDiferencial(float uA, float uB) {
  int pwmA = 0;
  if (fabsf(uA) > 1.0f) {
    pwmA = pwmDesdeU(uA);
    if (uA > 0) { digitalWrite(AIN1, HIGH); digitalWrite(AIN2, LOW); }
    else        { digitalWrite(AIN1, LOW);  digitalWrite(AIN2, HIGH); }
  } else {
    digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  }

  int pwmB = 0;
  if (fabsf(uB) > 1.0f) {
    pwmB = pwmDesdeU(uB);
    if (uB > 0) { digitalWrite(BIN1, HIGH); digitalWrite(BIN2, LOW); }
    else        { digitalWrite(BIN1, LOW);  digitalWrite(BIN2, HIGH); }
  } else {
    digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  }

  analogWrite(PWMA, pwmA);
  analogWrite(PWMB, pwmB);
}

void detenerMotores() {
  digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW);
  digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

void gestionarAlertas(bool caido, bool error_sensor, bool armado) {
  unsigned long ahora = millis();

  if (error_sensor) {
    digitalWrite(LED_VERDE, LOW);
    if (ahora - timer_alerta >= 150) {
      timer_alerta = ahora;
      bool estado = !digitalRead(LED_ROJO);
      digitalWrite(LED_ROJO, estado);
      digitalWrite(LED_AMARILLO, estado);
    }
  } else if (caido) {
    digitalWrite(LED_VERDE, LOW);
    digitalWrite(LED_AMARILLO, LOW);
    digitalWrite(LED_ROJO, HIGH);
    digitalWrite(PIN_BUZZER, (ahora / 250) % 2);
  } else {
    digitalWrite(LED_VERDE, armado ? HIGH : LOW);
    digitalWrite(LED_AMARILLO, armado ? LOW : HIGH);
    digitalWrite(LED_ROJO, LOW);
    digitalWrite(PIN_BUZZER, LOW);
  }
}
