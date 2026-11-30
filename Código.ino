/* ============================================================================
   MINI ROBOT AUTO-BALANCÍN — AVANCE 3 (versión 2)
   ME4250 Mecatrónica · Grupo 10 · Universidad de Chile
   ----------------------------------------------------------------------------
   CAMBIO RESPECTO A LA VERSIÓN 1
     El robot se "arrancaba" siempre hacia el frente. Causa: el setpoint no
     coincide con el ángulo de equilibrio real (centro de masa desplazado), así
     que el robot se sostiene inclinado y tiene que acelerar para no caerse.
     Solución: se agrega un LAZO EXTERNO DE VELOCIDAD que corrige el setpoint
     en tiempo real (sección 5.2). Como no hay encoders, la velocidad se estima
     con la señal u filtrada (u ∝ voltaje del motor ∝ velocidad de las ruedas).
   ----------------------------------------------------------------------------
   Control PID de inclinación con:
     - Sensor IMU MPU-9250 (acelerómetro + giroscopio) por I2C
     - Driver L298N
     - 2 motorreductores DC
     - Arduino UNO
   ----------------------------------------------------------------------------
   ESTRUCTURA DEL CÓDIGO (orden pedido por la rúbrica)
     1. CONFIGURACIÓN ....... todo lo que se edita está aquí (pines, PID, seguridad)
     2. VARIABLES GLOBALES
     3. SENSORES ............ MPU-9250: inicio, calibración, lectura y filtro
     4. MOTORES ............. L298N: zona muerta, compensación, dirección, parada
     5. PID ................. 5.1 lazo de ángulo (PID con anti-windup)
                              5.2 lazo de velocidad (corrige el setpoint)
     6. SEGURIDAD ........... corte por ángulo, rearme y falla del sensor
     7. TELEMETRÍA .......... salida para el Serial Plotter + comandos por Serial
     8. setup() y loop()
   ----------------------------------------------------------------------------
   CONEXIONES (iguales al Avance 2)
     MPU-9250:  VCC→3.3V | GND→GND | SCL→A5 | SDA→A4 | AD0→GND o libre (0x68)
     L298N:     IN1→D9 | IN2→D10 | ENA→D3 (motor izq.)
                IN3→D11 | IN4→D12 | ENB→D5 (motor der.)
                GND del L298N unido al GND del Arduino (tierra común)
                Jumpers ENA/ENB del L298N RETIRADOS
   ----------------------------------------------------------------------------
   CÓMO SE USA (resumen)
     1. MODO 1 → probar motores con las ruedas en el aire.
     2. MODO 2 → revisar los signos del sensor y medir el ángulo de equilibrio.
     3. MODO 0 → balancear y calibrar el PID con comandos desde el Serial Plotter:
          P20    → Kp = 20          S1.5  → setpoint = 1.5°
          I0.5   → Ki = 0.5         E2    → escalón temporal de +2° en el setpoint
          D0.6   → Kd = 0.6         ?     → imprime las constantes actuales
          V0.015 → Kv = 0.015       T0.004 → Kt = 0.004 (lazo de velocidad)
   ============================================================================ */

#include <Wire.h>


/* ============================================================================
   1. CONFIGURACIÓN
   ============================================================================ */

// ---------- 1.1 Modo de operación ----------
// 0 = BALANCEO      → funcionamiento normal con PID
// 1 = PRUEBA MOTOR  → ruedas en el aire: adelante 2 s, pausa, atrás 2 s, pausa
// 2 = SOLO SENSOR   → motores apagados; grafica ángulos para revisar signos
#define MODO 0

// ---------- 1.2 Pines del L298N (mismos que el Avance 2) ----------
const int IN1 = 9;    // Motor izquierdo, dirección
const int IN2 = 10;   // Motor izquierdo, dirección
const int ENA = 3;    // Motor izquierdo, PWM  (D3 ≈ 490 Hz)
const int IN3 = 11;   // Motor derecho, dirección
const int IN4 = 12;   // Motor derecho, dirección
const int ENB = 5;    // Motor derecho, PWM    (D5 ≈ 980 Hz)
// NOTA: si mueven el cable de ENA a D6, cambien ENA = 6 para que ambos
//       motores trabajen con la misma frecuencia de PWM.

// ---------- 1.3 Sensor MPU-9250 ----------
const int   MPU_ADDR  = 0x68;   // Dirección I2C (AD0 a GND o libre)
const float GYRO_SENS = 131.0;  // Sensibilidad del giroscopio [LSB/(°/s)] en ±250 °/s
const float ALPHA     = 0.98;   // Peso del giroscopio en el filtro complementario
const int   MUESTRAS_CALIBRACION = 500;

// Signo del ángulo del acelerómetro.
// Con el giroscopio en el eje Y, el ángulo consistente es atan2(-ax, az),
// por eso el valor por defecto es -1. Se verifica en MODO 2.
const int SIGNO_ACC = -1;

// ---------- 1.4 Controlador PID (valores iniciales para calibrar) ----------
float Kp = 27.0;   // [PWM / °]       Proporcional: fuerza de reacción
float Ki = 0.0;    // [PWM / (°·s)]   Integral: con el lazo de velocidad conviene
                   //                 dejarlo en 0 o muy bajo (ver sección 5.2)
float Kd = 1.0;    // [PWM / (°/s)]   Derivativo: amortigua oscilaciones

float setpointBase = 3.0;   // Ángulo de equilibrio medido [°]. Se mide en MODO 2.
const float U_I_MAX = 100.0; // Máximo aporte del término integral [PWM] (anti-windup)

// ---------- 1.4b Lazo de velocidad (evita que el robot se "arranque") ----------
// Si el robot avanza de forma sostenida, el setpoint se inclina hacia atrás
// para frenarlo. Ponga Kv = 0 y Kt = 0 para desactivar el lazo.
float Kv = 0.04;   // [° / PWM]       Inclinación de frenado por unidad de velocidad
float Kt = 0.008;   // [° / (PWM·s)]   Velocidad con que se autocorrige el equilibrio
const float TAU_VEL       = 0.15;   // [s] constante del filtro que estima la velocidad
const float MAX_CORR_VEL  = 6.0;   // [°] máxima corrección por velocidad
const float MAX_TRIM      = 6.0;   // [°] máxima autocorrección del equilibrio

// ---------- 1.5 Motores ----------
// +1 o -1. Define hacia dónde se mueven las ruedas cuando u > 0.
// Correcto: al inclinar el robot hacia adelante, las ruedas deben ir hacia adelante.
const int   SIGNO_MOTORES = 1;
const int   PWM_MIN    = 65;    // PWM mínimo que vence la fricción (zona muerta)
const float FACTOR_IZQ = 1.0;  // (0.85) Compensación del motor izquierdo (1.0 = sin compensar)
const float U_MIN      = 1.0;   // Bajo este |u| los motores no se activan

// ---------- 1.6 Seguridad ----------
const float ANGULO_CORTE  = 40.0;  // [°] sobre esto se apagan los motores
const float ANGULO_REARME = 5.0;   // [°] el control solo se activa cerca del equilibrio
const int   MAX_FALLAS_I2C = 3;    // lecturas fallidas seguidas antes de apagar

// ---------- 1.7 Tiempos ----------
const unsigned long PERIODO_US   = 5000;  // Lazo de control fijo: 5 ms = 200 Hz
const int   DIV_TELEMETRIA       = 4;     // Envía datos cada 4 lazos = 50 Hz
const unsigned long DURACION_ESCALON_MS = 1500; // Duración del escalón (comando E)
const float ESCALA_U = 0.1;  // u se grafica ×0.1 para que quepa junto al ángulo


/* ============================================================================
   2. VARIABLES GLOBALES
   ============================================================================ */

// Sensor
float accAngle     = 0.0;   // Ángulo según el acelerómetro [°]
float gyroRate     = 0.0;   // Velocidad angular según el giroscopio [°/s]
float gyroOffset   = 0.0;   // Offset del giroscopio medido en reposo [°/s]
float anguloActual = 0.0;   // Ángulo estimado por el filtro complementario [°]

// Control
float setpoint = 0.0;       // Setpoint en uso = base + trim - corrección + escalón
float integral = 0.0;       // Acumulador del término integral [°·s]
float u        = 0.0;       // Señal de control [-255, 255]

// Lazo de velocidad
float velEst   = 0.0;       // Velocidad estimada (u filtrada) [PWM]
float trim     = 0.0;       // Autocorrección acumulada del ángulo de equilibrio [°]
float escalon  = 0.0;       // Escalón temporal activo (comando E) [°]

// Estado
bool armado = false;        // true = el PID está controlando los motores
int  fallasI2C = 0;
bool escalonActivo = false;
unsigned long tEscalon = 0;
unsigned long tAnterior = 0;
int  contTelemetria = 0;


/* ============================================================================
   3. SENSORES — MPU-9250
   ============================================================================ */

// Escribe un byte en un registro del MPU. Devuelve true si el MPU respondió.
bool mpuEscribir(uint8_t registro, uint8_t valor) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(registro);
  Wire.write(valor);
  return Wire.endTransmission(true) == 0;
}

// Lee 2 bytes seguidos (alto y bajo) y los une en un entero de 16 bits.
// Se leen en variables separadas para garantizar el orden de lectura.
int16_t leer16() {
  uint8_t alto = Wire.read();
  uint8_t bajo = Wire.read();
  return (int16_t)((alto << 8) | bajo);
}

// Despierta el MPU y configura filtros y rangos.
bool initMPU() {
  bool ok = mpuEscribir(0x6B, 0x00);   // PWR_MGMT_1: sale del modo reposo
  delay(10);
  ok &= mpuEscribir(0x1A, 0x03);       // CONFIG: filtro pasa bajos ≈ 41 Hz
                                       // (0x04 ≈ 20 Hz: menos ruido pero más retraso)
  ok &= mpuEscribir(0x1B, 0x00);       // GYRO_CONFIG: ±250 °/s  → 131 LSB/(°/s)
  ok &= mpuEscribir(0x1C, 0x00);       // ACCEL_CONFIG: ±2 g
  return ok;
}

// Lee acelerómetro y giroscopio (14 bytes desde el registro 0x3B)
// y calcula accAngle y gyroRate. Devuelve false si la lectura falló.
bool leerMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                                   // Primer registro: ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;

  int16_t ax = leer16();
  int16_t ay = leer16();  (void)ay;                   // No se usa
  int16_t az = leer16();
  leer16();                                           // Temperatura (se descarta)
  int16_t gx = leer16();  (void)gx;                   // No se usa
  int16_t gy = leer16();                              // Eje de inclinación
  int16_t gz = leer16();  (void)gz;                   // No se usa

  // Ángulo por gravedad: preciso a largo plazo, pero ruidoso con vibraciones
  accAngle = atan2(SIGNO_ACC * (float)ax, (float)az) * RAD_TO_DEG;
  // Velocidad angular: rápida y limpia, pero su integral deriva con el tiempo
  gyroRate = (float)gy / GYRO_SENS - gyroOffset;
  return true;
}

// Con el robot quieto: mide el offset del giroscopio y el ángulo inicial.
void calibrarMPU() {
  gyroOffset = 0.0;
  float sumaGyro = 0.0, sumaAcc = 0.0;
  int validas = 0;

  for (int i = 0; i < MUESTRAS_CALIBRACION; i++) {
    if (leerMPU()) {
      sumaGyro += gyroRate;
      sumaAcc  += accAngle;
      validas++;
    }
    delay(3);
  }

  if (validas > 0) {
    gyroOffset   = sumaGyro / validas;   // El giroscopio en reposo debería marcar 0
    anguloActual = sumaAcc / validas;    // El filtro parte desde el ángulo real
  }
}

// Filtro complementario: une giroscopio (corto plazo) y acelerómetro (largo plazo).
void actualizarAngulo(float dt) {
  anguloActual = ALPHA * (anguloActual + gyroRate * dt) + (1.0 - ALPHA) * accAngle;
}


/* ============================================================================
   4. MOTORES — L298N
   ============================================================================ */

void configurarMotores() {
  pinMode(IN1, OUTPUT);  pinMode(IN2, OUTPUT);  pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT);  pinMode(IN4, OUTPUT);  pinMode(ENB, OUTPUT);
}

void detenerMotores() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);
}

// Recibe u en [-255, 255]. El signo define la dirección y la magnitud, la velocidad.
void moverMotores(float senal) {
  senal *= SIGNO_MOTORES;
  float magnitud = fabs(senal);

  if (magnitud < U_MIN) {          // Señal despreciable: no mover
    detenerMotores();
    return;
  }

  // Compensación de zona muerta: se mapea [0, 255] a [PWM_MIN, 255] de forma
  // continua, en vez de saltar de golpe a PWM_MIN (evita vibraciones).
  magnitud = constrain(magnitud, 0, 255);
  int pwmBase = PWM_MIN + (int)(magnitud * (255 - PWM_MIN) / 255.0);

  // Compensación del motor izquierdo, sin bajar de la zona muerta.
  int pwmIzq = max(PWM_MIN, (int)(pwmBase * FACTOR_IZQ));
  int pwmDer = pwmBase;

  // Dirección. Los motores van montados en espejo, por eso la lógica se invierte.
  if (senal > 0) {
    digitalWrite(IN1, LOW);   digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH);  digitalWrite(IN4, LOW);
  } else {
    digitalWrite(IN1, HIGH);  digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);   digitalWrite(IN4, HIGH);
  }

  analogWrite(ENA, pwmIzq);
  analogWrite(ENB, pwmDer);
}

// MODO 1: secuencia de prueba sin bloquear el programa.
void pruebaMotores() {
  unsigned long t = millis() % 6000;            // Ciclo de 6 s
  if      (t < 2000) moverMotores(100);         // 0–2 s: adelante
  else if (t < 3000) detenerMotores();          // 2–3 s: pausa
  else if (t < 5000) moverMotores(-100);        // 3–5 s: atrás
  else               detenerMotores();          // 5–6 s: pausa
}


/* ============================================================================
   5. PID
   ============================================================================ */

// ---------------- 5.1 Lazo de ángulo (lazo interno) ----------------
// u = Kp·e + Ki·∫e dt + Kd·(dθ/dt)
//   e     = ángulo - setpoint
//   dθ/dt = velocidad angular medida directamente por el giroscopio.
// Usar el giroscopio para el término D (en vez de derivar el error):
//   - da una señal mucho menos ruidosa y sin retraso;
//   - evita el "salto derivativo" cuando cambia el setpoint (prueba de escalón).

float calcularPID(float angulo, float velAngular, float dt) {
  float error = angulo - setpoint;

  // --- P ---
  float P = Kp * error;

  // --- I con anti-windup ---
  // El aporte integral se limita a ±U_I_MAX para que no se sature.
  if (Ki > 0.0) {
    integral += error * dt;
    float limite = U_I_MAX / Ki;
    integral = constrain(integral, -limite, limite);
  } else {
    integral = 0.0;
  }
  float I = Ki * integral;

  // --- D ---
  float D = Kd * velAngular;

  return constrain(P + I + D, -255.0, 255.0);
}

// ---------------- 5.2 Lazo de velocidad (lazo externo) ----------------
// Problema: si el setpoint no es exactamente el ángulo de equilibrio real, el
// PID mantiene al robot levemente inclinado y éste debe acelerar sin parar
// para no caerse → se "arranca" hacia un lado.
//
// Idea: para frenar un robot balancín hay que inclinarlo hacia atrás.
// Entonces el setpoint se calcula como:
//
//   setpoint = setpointBase + trim − Kv·velEst + escalón
//
//   velEst : u filtrada (pasa bajos). Sin encoders, u es proporcional al
//            voltaje del motor y, por lo tanto, a la velocidad de las ruedas.
//   −Kv·velEst : si el robot avanza, el setpoint se inclina hacia atrás y lo
//            frena (acción proporcional a la velocidad).
//   trim   : integral lenta de la velocidad. Encuentra sola el verdadero
//            ángulo de equilibrio, aunque setpointBase esté mal medido.
//
// Todo está en el mismo sistema de signos que u, así que funciona sin importar
// el valor de SIGNO_MOTORES o SIGNO_ACC.
void actualizarSetpoint(float dt) {
  // Estimación de velocidad: filtro pasa bajos de primer orden sobre u
  velEst += (u - velEst) * dt / TAU_VEL;

  // Autocorrección lenta del ángulo de equilibrio
  trim -= Kt * velEst * dt;
  trim  = constrain(trim, -MAX_TRIM, MAX_TRIM);

  // Corrección rápida proporcional a la velocidad
  float corr = constrain(Kv * velEst, -MAX_CORR_VEL, MAX_CORR_VEL);

  setpoint = setpointBase + trim - corr + escalon;
}


/* ============================================================================
   6. SEGURIDAD
   ============================================================================ */

// Corte por ángulo y rearme.
//  - Si el robot se inclina más que ANGULO_CORTE: motores apagados (se cayó).
//  - Solo vuelve a controlar cuando se lo levanta cerca del equilibrio.
//    Así no se activa estando apoyado en la barra de descanso.
void actualizarSeguridad(float angulo) {
  float desvio = fabs(angulo - setpoint);

  if (armado && desvio > ANGULO_CORTE) {
    armado = false;
    detenerMotores();
    integral = 0.0;
    velEst = 0.0;     // Se olvida la velocidad; el trim aprendido se conserva
    Serial.println(F("# CORTE: angulo fuera de rango, motores apagados"));
  } else if (!armado && desvio < ANGULO_REARME) {
    armado = true;
    integral = 0.0;
    velEst = 0.0;
    Serial.println(F("# ARMADO: control activo"));
  }
}

// Si el sensor deja de responder, se apaga todo y se intenta reiniciar el MPU.
void manejarFallaI2C() {
  fallasI2C++;
  if (fallasI2C >= MAX_FALLAS_I2C) {
    armado = false;
    detenerMotores();
    integral = 0.0;
    velEst = 0.0;
    Serial.println(F("# ERROR: MPU sin respuesta, reiniciando sensor"));
    initMPU();
    fallasI2C = 0;
  }
}


/* ============================================================================
   7. TELEMETRÍA Y COMANDOS
   ============================================================================ */
// Formato "Etiqueta:valor,Etiqueta:valor": el Serial Plotter lo grafica con nombres.

void enviarTelemetria() {
  Serial.print(F("Angulo:"));     Serial.print(anguloActual, 2);
  Serial.print(F(",Setpoint:"));  Serial.print(setpoint, 2);
  Serial.print(F(",u_x0.1:"));    Serial.println(u * ESCALA_U, 2);
}

// MODO 2: para revisar signos. Al inclinar el robot lentamente, Acc y Filtro
// deben moverse en el MISMO sentido, y Gyro debe ser positivo mientras el ángulo sube.
void enviarTelemetriaSensor() {
  Serial.print(F("Acc:"));        Serial.print(accAngle, 2);
  Serial.print(F(",Filtro:"));    Serial.print(anguloActual, 2);
  Serial.print(F(",Gyro_x0.1:")); Serial.println(gyroRate * 0.1, 2);
}

void imprimirConstantes() {
  Serial.print(F("# Kp="));  Serial.print(Kp, 3);
  Serial.print(F(" Ki="));   Serial.print(Ki, 3);
  Serial.print(F(" Kd="));   Serial.print(Kd, 3);
  Serial.print(F(" Kv="));   Serial.print(Kv, 4);
  Serial.print(F(" Kt="));   Serial.print(Kt, 4);
  Serial.print(F(" SP="));   Serial.print(setpointBase, 2);
  // Equilibrio real aprendido: copiar este valor en setpointBase (sección 1.4)
  Serial.print(F(" Equilibrio_real="));  Serial.println(setpointBase + trim, 2);
}

// Interpreta un comando: letra + número (ej. "P25").
void procesarComando(char *cmd) {
  char letra = toupper(cmd[0]);
  float valor = atof(cmd + 1);

  switch (letra) {
    case 'P': Kp = valor; break;
    case 'I': Ki = valor; integral = 0.0; break;
    case 'D': Kd = valor; break;
    case 'S': setpointBase = valor; trim = 0.0; break;   // Nuevo equilibrio base
    case 'V': Kv = valor; break;
    case 'T': Kt = valor; break;
    case 'E':                                   // Escalón temporal en el setpoint
      escalon = valor;
      escalonActivo = true;
      tEscalon = millis();
      break;
    case '?': break;
    default:  return;                           // Comando desconocido: se ignora
  }
  imprimirConstantes();
}

// Lee comandos del puerto serie sin detener el lazo de control.
void leerComandos() {
  static char buffer[16];
  static uint8_t n = 0;

  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (n > 0) {
        buffer[n] = '\0';
        procesarComando(buffer);
        n = 0;
      }
    } else if (n < sizeof(buffer) - 1) {
      buffer[n++] = c;
    }
  }
}


/* ============================================================================
   8. SETUP Y LOOP
   ============================================================================ */

void setup() {
  // Primero los motores: así quedan apagados desde el arranque.
  configurarMotores();
  detenerMotores();

  Serial.begin(115200);

  Wire.begin();
  Wire.setClock(400000);              // I2C rápido (400 kHz). Si hay errores, comentar.
  Wire.setWireTimeout(3000, true);    // Evita que el programa se cuelgue si falla el I2C
  delay(500);

  if (!initMPU()) {
    Serial.println(F("# ERROR: MPU no responde. Revisar SDA, SCL y AD0"));
  }

  Serial.println(F("# Calibrando giroscopio: NO mover el robot..."));
  calibrarMPU();
  Serial.println(F("# Calibracion lista"));

  setpoint = setpointBase;
  imprimirConstantes();
  tAnterior = micros();
}

void loop() {
  leerComandos();

  // ---------- Lazo de periodo fijo (5 ms) ----------
  unsigned long ahora = micros();
  if (ahora - tAnterior < PERIODO_US) return;
  float dt = (ahora - tAnterior) * 1e-6;
  tAnterior = ahora;
  if (dt > 0.05) dt = PERIODO_US * 1e-6;   // Protección ante pausas largas

#if MODO == 1
  // ---------- PRUEBA DE MOTORES ----------
  pruebaMotores();
  return;
#endif

  // ---------- SENSORES ----------
  if (!leerMPU()) {
    manejarFallaI2C();
    return;
  }
  fallasI2C = 0;
  actualizarAngulo(dt);

#if MODO == 2
  // ---------- SOLO SENSOR ----------
  detenerMotores();
  if (++contTelemetria >= DIV_TELEMETRIA) {
    contTelemetria = 0;
    enviarTelemetriaSensor();
  }
  return;
#endif

  // ---------- Fin del escalón temporal ----------
  if (escalonActivo && millis() - tEscalon >= DURACION_ESCALON_MS) {
    escalon = 0.0;
    escalonActivo = false;
  }

  // ---------- SEGURIDAD ----------
  actualizarSeguridad(anguloActual);

  // ---------- LAZO DE VELOCIDAD → SETPOINT ----------
  if (armado) actualizarSetpoint(dt);
  else        setpoint = setpointBase + trim + escalon;

  // ---------- PID (LAZO DE ÁNGULO) → MOTORES ----------
  if (armado) {
    u = calcularPID(anguloActual, gyroRate, dt);
    moverMotores(u);
  } else {
    u = 0.0;
    detenerMotores();
  }

  // ---------- TELEMETRÍA ----------
  if (++contTelemetria >= DIV_TELEMETRIA) {
    contTelemetria = 0;
    enviarTelemetria();
  }
}
