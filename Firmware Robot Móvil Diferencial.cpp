/*
   Robot Móvil Diferencial - Entrega Final (Lab 6) - BUSES I2C SEPARADOS
   Hardware: ESP32 + L298N + HC-SR04 + RemoteXY BLE
   - Bus I2C 0 (Wire, pines 21/22): HMC5983 (0x1E)
   - Bus I2C 1 (Wire1, pines 18/19): MPU6050 (0x68)
*/

//////////////////////////////////////////////
//        RemoteXY include library          //
//////////////////////////////////////////////

#define REMOTEXY_MODE__ESP32CORE_BLE
#include <BLEDevice.h>
#define REMOTEXY_BLUETOOTH_NAME "RemoteXY"
#include <RemoteXY.h>

// RemoteXY GUI configuration
#pragma pack(push, 1)
uint8_t const PROGMEM RemoteXY_CONF_PROGMEM[] =   // 362 bytes V19 , PRO license required
  { 255,9,0,17,0,99,1,19,0,0,0,0,31,1,106,200,1,1,17,0,
  1,42,122,24,24,0,2,24,226,134,145,0,1,16,145,24,24,0,2,24,
  226,134,144,0,1,41,166,24,24,0,2,8,226,134,147,0,1,66,145,24,
  24,0,2,24,226,134,146,0,2,57,7,44,22,1,2,26,31,31,65,85,
  84,79,0,77,65,78,0,7,8,16,40,10,118,64,2,26,2,7,8,37,
  40,10,118,64,2,26,2,71,4,51,49,49,59,0,2,24,255,0,0,0,
  0,0,0,180,67,0,0,180,66,0,0,52,66,0,0,112,65,24,0,67,
  58,40,40,10,78,2,26,2,67,57,61,40,10,78,2,26,2,67,57,83,
  40,10,78,2,26,2,74,1,103,103,11,93,2,30,6,64,77,65,78,85,
  65,76,0,64,64,65,76,73,78,69,65,78,68,79,32,82,85,77,66,79,
  0,119,64,65,86,65,78,90,65,78,68,79,0,37,64,69,86,65,68,73,
  69,78,68,79,32,79,66,83,84,65,67,85,76,79,0,64,64,82,69,84,
  79,77,65,78,68,79,32,82,85,77,66,79,0,120,64,77,69,84,65,32,
  65,76,67,65,78,90,65,68,65,0,129,7,6,44,8,64,24,68,105,114,
  101,99,99,105,195,179,110,32,40,194,176,41,0,129,2,28,52,8,64,24,
  68,105,115,116,97,110,99,105,97,32,40,99,109,41,0,129,65,31,26,9,
  64,24,65,99,116,117,97,108,0,129,61,52,33,9,64,24,79,98,106,101,
  116,105,118,111,0,129,57,74,41,9,64,24,79,98,115,116,97,99,117,108,
  111,0 };

struct {
  // input variables
  uint8_t button_01; // Adelante
  uint8_t button_02; // Izquierda
  uint8_t button_03; // Atrás
  uint8_t button_04; // Derecha
  uint8_t switch_01; // 1 = AUTO, 0 = MAN
  int16_t edit_01;   // Dirección deseada (°)
  int16_t edit_02;   // Distancia deseada (cm)

  // output variables
  float instrument_01; // Brújula (0 a 360)
  float value_01;      // Actual (°)
  float value_02;      // Objetivo (°)
  float value_03;      // Obstáculo (cm)
  uint8_t strings_01;  // 1:MANUAL, 2:ALINEANDO, 3:AVANZANDO, 4:EVADIENDO, 5:RETOMANDO, 6:META

  // other variable
  uint8_t connect_flag;
} RemoteXY;
#pragma pack(pop)

/////////////////////////////////////////////
//     HARDWARE, SENSORES Y PARÁMETROS     //
/////////////////////////////////////////////
#include <Wire.h>
#include <math.h>

#define HMC5983_ADDR 0x1E
#define MPU6050_ADDR 0x68

// Pines Puente H L298N
const int ENA = 14, IN1 = 27, IN2 = 26;
const int ENB = 32, IN3 = 25, IN4 = 33;
const int freq = 5000, resolution = 8;

// Pines Sensor Ultrasónico HC-SR04
const int TRIG_PIN = 12;
const int ECHO_PIN = 13;

// --- PARÁMETROS DE CALIBRACIÓN ---
int offsetBrujula = 216;               // Ajusta si el Norte cambió con los motores nuevos
const bool INVERTIR_GIRO_AUTO = false; // Cambia a 'true' si en AUTO gira al lado contrario
float cmPorSegundo = 32.0;             // Calibrar en el piso (cm recorridos en 1 seg a VEL_CRUCERO)
const int VEL_CRUCERO = 85;            // Velocidad de avance autónomo
const int PWM_MIN_GIRO = 75;           // Fuerza mínima para romper fricción estática al girar
const int PWM_MAX_GIRO = 85;           // Tope de giro
const int TOLERANCIA_ANGULO = 12;      // Margen aceptable en grados (±12°)
const int DIST_OBSTACULO = 30;         // Distancia mínima para activar evasión (cm)
const unsigned long TIEMPO_RODEO_MS = 1200;

// Multiplicadores de motores
const float MULT_IZQ_ADEL = 1.0;
const float MULT_DER_ADEL = 1.0;
const float MULT_IZQ_ATRAS = 1.0;
const float MULT_DER_ATRAS = 1.0;

// Ganancias Control PD en avance autónomo
const float Kp_avance = 0.65;
const float Kd_avance = 0.05;

// --- VARIABLES DE SENSORES ---
unsigned long tiempoBrujula = 0;
unsigned long tiempoGyro = 0;
unsigned long tiempoUltrasonico = 0;

int distanciaCm = 130;
int contadorObstaculo = 0;
int grados = 0;
float xFilt = 0, yFilt = 0;
bool primeraLecturaMag = true;
float velAngularZ = 0.0;
float gyroZOffset = 0.0;

// --- MÁQUINA DE ESTADOS AUTÓNOMA (FSM) ---
enum EstadoRobot {
  ESTADO_MANUAL,
  ESTADO_ALINEAR,
  ESTADO_AVANZAR,
  ESTADO_EVADIR_GIRO,
  ESTADO_EVADIR_RODEO,
  ESTADO_META
};

EstadoRobot estadoActual = ESTADO_MANUAL;
uint8_t switchAnterior = 0;

int anguloObjetivo = 0;
int anguloEvasion = 0;
float distanciaObjetivo = 0.0;
float distanciaRecorrida = 0.0;
bool esRetorno = false;

unsigned long tiempoEstado = 0;
unsigned long tiempoEstable = 0;
unsigned long tiempoOdomAnterior = 0;

int calcularErrorAngular(int objetivo, int actual) {
  int error = objetivo - actual;
  if (error < -180) error += 360;
  if (error > 180)  error -= 360;
  return error;
}

int calcularGiroConPulsos(int error, unsigned long ahora) {
  int direccion = (error > 0) ? 1 : -1;
  if (INVERTIR_GIRO_AUTO) direccion = -direccion;

  if (abs(error) > 35) {
    return direccion * PWM_MAX_GIRO;
  } else {
    if ((ahora % 160) < 60) {
      return direccion * PWM_MIN_GIRO;
    } else {
      return 0;
    }
  }
}

void setup()
{
  RemoteXY_Init();

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);

  ledcAttach(ENA, freq, resolution);
  ledcAttach(ENB, freq, resolution);

  // Bus I2C 0: EXCLUSIVO para la brújula HMC5983 (Pines 21 y 22)
  Wire.begin(21, 22);
  Wire.setClock(100000);
  Wire.setTimeOut(10);

  // Bus I2C 1: EXCLUSIVO para el giroscopio MPU6050 (Pines 18 y 19)
  Wire1.begin(18, 19);
  Wire1.setClock(100000);
  Wire1.setTimeOut(10);

  // 1. Inicializar HMC5983 a 75 Hz en Wire
  Wire.beginTransmission(HMC5983_ADDR);
  Wire.write(0x00);
  Wire.write(0x18);
  Wire.endTransmission();

  Wire.beginTransmission(HMC5983_ADDR);
  Wire.write(0x01);
  Wire.write(0x20);
  Wire.endTransmission();

  Wire.beginTransmission(HMC5983_ADDR);
  Wire.write(0x02);
  Wire.write(0x00);
  Wire.endTransmission();

  // 2. Inicializar MPU6050 en Wire1
  Wire1.beginTransmission(MPU6050_ADDR);
  Wire1.write(0x6B);
  Wire1.write(0x00);
  Wire1.endTransmission(true);

  // 3. Auto-calibración rápida del cero del Giroscopio Z en Wire1
  long sumaGyro = 0;
  int lecturasValidas = 0;
  for (int i = 0; i < 50; i++) {
    Wire1.beginTransmission(MPU6050_ADDR);
    Wire1.write(0x47);
    if (Wire1.endTransmission(false) == 0) {
      Wire1.requestFrom(MPU6050_ADDR, 2, true);
      if (Wire1.available() == 2) {
        int16_t rawZ = Wire1.read() << 8 | Wire1.read();
        sumaGyro += rawZ;
        lecturasValidas++;
      }
    }
    delay(5);
  }
  if (lecturasValidas > 0) {
    gyroZOffset = (sumaGyro / (float)lecturasValidas) / 131.0;
  }

  RemoteXY.strings_01 = 1; // "MANUAL"
}

void loop()
{
  RemoteXYEngine.handler();
  unsigned long ahora = millis();

  // ---------------------------------------------------------
  // 1. LECTURA DE SENSORES (BUSES SEPARADOS)
  // ---------------------------------------------------------

  // A) Giroscopio MPU6050 por Wire1 (cada 40 ms)
  if (ahora - tiempoGyro >= 40) {
    tiempoGyro = ahora;
    Wire1.beginTransmission(MPU6050_ADDR);
    Wire1.write(0x47);
    if (Wire1.endTransmission(false) == 0) {
      Wire1.requestFrom(MPU6050_ADDR, 2, true);
      if (Wire1.available() == 2) {
        int16_t rawZ = Wire1.read() << 8 | Wire1.read();
        velAngularZ = (rawZ / 131.0) - gyroZOffset;
        if (abs(velAngularZ) < 1.5) velAngularZ = 0.0;
      }
    }
  }

  // B) Brújula HMC5983 por Wire (cada 30 ms)
  if (ahora - tiempoBrujula >= 30) {
    tiempoBrujula = ahora;
    Wire.beginTransmission(HMC5983_ADDR);
    Wire.write(0x03);
    if (Wire.endTransmission(false) == 0) {
      Wire.requestFrom(HMC5983_ADDR, 6, true);
      if (Wire.available() >= 6) {
        int16_t x = Wire.read() << 8 | Wire.read();
        int16_t z = Wire.read() << 8 | Wire.read();
        int16_t y = Wire.read() << 8 | Wire.read();

        if (primeraLecturaMag) {
          xFilt = x;
          yFilt = y;
          primeraLecturaMag = false;
        } else {
          xFilt = (0.85 * x) + (0.15 * xFilt);
          yFilt = (0.85 * y) + (0.15 * yFilt);
        }

        float heading = atan2(yFilt, xFilt) - 0.078;
        if (heading < 0) heading += 2 * PI;
        if (heading > 2 * PI) heading -= 2 * PI;

        grados = (int)(heading * 180.0 / PI);
        grados = grados - offsetBrujula;
        if (grados < 0) grados += 360;
        grados = grados % 360;

        RemoteXY.instrument_01 = grados;
        RemoteXY.value_01 = grados; // Actual (°)
      }
    }
  }

  // C) Ultrasónico HC-SR04 (cada 120 ms, timeout corto 8 ms)
  if (ahora - tiempoUltrasonico >= 120) {
    tiempoUltrasonico = ahora;
    digitalWrite(TRIG_PIN, LOW); delayMicroseconds(2);
    digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
    digitalWrite(TRIG_PIN, LOW);
    long duracion = pulseIn(ECHO_PIN, HIGH, 8000);

    if (duracion == 0) distanciaCm = 135;
    else distanciaCm = duracion * 0.034 / 2;

    RemoteXY.value_03 = distanciaCm; // Obstáculo (cm)

    if (distanciaCm > 2 && distanciaCm < DIST_OBSTACULO) {
      if (contadorObstaculo < 5) contadorObstaculo++;
    } else {
      contadorObstaculo = 0;
    }
  }

  // ---------------------------------------------------------
  // 2. GESTIÓN DEL SWITCH (CONFIGURAS EN MAN, ARRANCAS EN AUTO)
  // ---------------------------------------------------------
  if (RemoteXY.switch_01 == 0) {
    estadoActual = ESTADO_MANUAL;
    esRetorno = false;
    anguloObjetivo = ((RemoteXY.edit_01 % 360) + 360) % 360;
    RemoteXY.value_02 = anguloObjetivo;
  }
  else if (RemoteXY.switch_01 == 1 && switchAnterior == 0) {
    anguloObjetivo = ((RemoteXY.edit_01 % 360) + 360) % 360;
    distanciaObjetivo = constrain(RemoteXY.edit_02, 0, 500);
    distanciaRecorrida = 0.0;
    contadorObstaculo = 0;
    esRetorno = false;
    estadoActual = ESTADO_ALINEAR;
    tiempoEstado = ahora;
    tiempoEstable = 0;
    RemoteXY.value_02 = anguloObjetivo;
  }
  switchAnterior = RemoteXY.switch_01;

  // ---------------------------------------------------------
  // 3. MÁQUINA DE ESTADOS (CÁLCULO DE ejeY y ejeX)
  // ---------------------------------------------------------
  int ejeY = 0;
  int ejeX = 0;

  switch (estadoActual) {

    case ESTADO_MANUAL: {
      RemoteXY.strings_01 = 1; // "MANUAL"
      ejeY = (RemoteXY.button_01 - RemoteXY.button_03) * 100;
      ejeX = (RemoteXY.button_04 - RemoteXY.button_02) * 100;

      if (contadorObstaculo >= 2 && ejeY > 0) {
        ejeY = 0;
      }
      break;
    }

    case ESTADO_ALINEAR: {
      RemoteXY.strings_01 = esRetorno ? 5 : 2;
      int error = calcularErrorAngular(anguloObjetivo, grados);

      if (abs(error) > TOLERANCIA_ANGULO) {
        tiempoEstable = 0;
        ejeX = calcularGiroConPulsos(error, ahora);
      } else {
        ejeX = 0;
        if (tiempoEstable == 0) tiempoEstable = ahora;
        if (ahora - tiempoEstable >= 300) {
          if (distanciaRecorrida >= distanciaObjetivo) {
            estadoActual = ESTADO_META;
          } else {
            esRetorno = false;
            contadorObstaculo = 0;
            estadoActual = ESTADO_AVANZAR;
            tiempoOdomAnterior = ahora;
          }
        }
      }
      break;
    }

    case ESTADO_AVANZAR: {
      RemoteXY.strings_01 = 3; // "AVANZANDO"

      if (contadorObstaculo >= 2) {
        anguloEvasion = (anguloObjetivo + 70) % 360;
        contadorObstaculo = 0;
        estadoActual = ESTADO_EVADIR_GIRO;
        tiempoEstado = ahora;
        break;
      }

      float dt = (ahora - tiempoOdomAnterior) / 1000.0;
      tiempoOdomAnterior = ahora;
      if (dt > 0 && dt < 0.5) {
        distanciaRecorrida += cmPorSegundo * dt;
      }

      if (distanciaRecorrida >= distanciaObjetivo) {
        estadoActual = ESTADO_META;
        break;
      }

      ejeY = VEL_CRUCERO;
      int error = calcularErrorAngular(anguloObjetivo, grados);
      if (INVERTIR_GIRO_AUTO) error = -error;
      float correccion = (error * Kp_avance) - (velAngularZ * Kd_avance);
      ejeX = constrain((int)correccion, -25, 25);
      break;
    }

    case ESTADO_EVADIR_GIRO: {
      RemoteXY.strings_01 = 4; // "EVADIENDO OBSTACULO"
      int error = calcularErrorAngular(anguloEvasion, grados);

      if (abs(error) > 15 && (ahora - tiempoEstado < 2500)) {
        ejeX = calcularGiroConPulsos(error, ahora);
      } else {
        if (contadorObstaculo >= 2 && (ahora - tiempoEstado < 3500)) {
          anguloEvasion = (anguloEvasion + 45) % 360;
          tiempoEstado = ahora;
        } else {
          contadorObstaculo = 0;
          estadoActual = ESTADO_EVADIR_RODEO;
          tiempoEstado = ahora;
        }
      }
      break;
    }

    case ESTADO_EVADIR_RODEO: {
      RemoteXY.strings_01 = 4; // "EVADIENDO OBSTACULO"

      if (contadorObstaculo >= 2) {
        anguloEvasion = (grados + 60) % 360;
        contadorObstaculo = 0;
        estadoActual = ESTADO_EVADIR_GIRO;
        tiempoEstado = ahora;
        break;
      }

      if (ahora - tiempoEstado < TIEMPO_RODEO_MS) {
        ejeY = VEL_CRUCERO;
        int error = calcularErrorAngular(anguloEvasion, grados);
        if (INVERTIR_GIRO_AUTO) error = -error;
        float correccion = (error * Kp_avance) - (velAngularZ * Kd_avance);
        ejeX = constrain((int)correccion, -25, 25);
      } else {
        esRetorno = true;
        estadoActual = ESTADO_ALINEAR;
        tiempoEstado = ahora;
        tiempoEstable = 0;
      }
      break;
    }

    case ESTADO_META: {
      RemoteXY.strings_01 = 6; // "META ALCANZADA"
      ejeY = 0;
      ejeX = 0;
      break;
    }
  }

  // ---------------------------------------------------------
  // 4. MEZCLA DE TRACCIÓN DIFERENCIAL Y PUENTE H L298N
  // ---------------------------------------------------------
  int motorIzq = constrain(ejeY + ejeX, -100, 100);
  int motorDer = constrain(ejeY - ejeX, -100, 100);

  float pwmIzqF = map(abs(motorIzq), 0, 100, 0, 255);
  float pwmDerF = map(abs(motorDer), 0, 100, 0, 255);

  if (ejeY > 0) {
    pwmIzqF *= MULT_IZQ_ADEL;
    pwmDerF *= MULT_DER_ADEL;
  } else if (ejeY < 0) {
    pwmIzqF *= MULT_IZQ_ATRAS;
    pwmDerF *= MULT_DER_ATRAS;
  }

  int pwmIzq = (int)pwmIzqF;
  int pwmDer = (int)pwmDerF;

  if (motorIzq > 0)      { digitalWrite(IN1, LOW);  digitalWrite(IN2, HIGH); }
  else if (motorIzq < 0) { digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);  }
  else                   { digitalWrite(IN1, LOW);  digitalWrite(IN2, LOW);  }

  if (motorDer > 0)      { digitalWrite(IN3, LOW);  digitalWrite(IN4, HIGH); }
  else if (motorDer < 0) { digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);  }
  else                   { digitalWrite(IN3, LOW);  digitalWrite(IN4, LOW);  }

  ledcWrite(ENA, pwmIzq);
  ledcWrite(ENB, pwmDer);
}