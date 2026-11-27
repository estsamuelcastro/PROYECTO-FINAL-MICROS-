# Sistema Automático de Conteo de Monedas con Visión por Computador, Brazo Robótico y Robot Móvil

Este repositorio documenta el desarrollo e integración de un sistema mecatrónico para el **conteo automático de monedas mediante visión por computador**, controlado con microcontroladores **ESP32**. El proyecto combina manufactura aditiva (impresión 3D), procesamiento de imágenes desde la cámara de un teléfono móvil, manipulación mediante un brazo robótico y transporte autónomo/teleoperado sobre una plataforma móvil diferencial.

---

## Descripción General del Proyecto

El sistema automatiza el flujo de inspección, conteo y manejo de monedas integrando cuatro subsistemas principales:

1. **Visión por computador (Cámara de teléfono móvil):** Captura el flujo de monedas en tiempo real para detectarlas y contabilizarlas automáticamente.
2. **Banda transportadora (Impresa en 3D):** Desplaza las monedas de forma controlada a través de la zona de visión de la cámara.
3. **Brazo robótico de 4 GDL (Impreso en 3D):** Ejecuta tareas de manipulación y posicionamiento mediante cuatro servomotores gestionados desde una interfaz web alojada en la ESP32.
4. **Robot móvil diferencial:** Plataforma con tracción diferencial controlada por ESP32 vía Bluetooth Low Energy (BLE), capaz de operar de forma manual o autónoma con control de rumbo y evasión de obstáculos.

---

## Estructura del Repositorio

```text
.
├── README.md
├── brazo_robotico/
│   └── index.html          # Interfaz web de control para los 4 servomotores (ESP32)
└── robot_movil/
    └── robot_movil.ino     # Firmware ESP32 del robot móvil diferencial (RemoteXY BLE)
```

---

## Arquitectura Específica de los Módulos

### 1. Panel Web de Control del Brazo Robótico (`brazo_robotico/index.html`)

Interfaz web ligera desarrollada en **HTML5, CSS3 y JavaScript puro**, diseñada para ser servida directamente desde la memoria de la **ESP32** y operar desde cualquier navegador móvil o de escritorio sin dependencias externas.

#### Estructura de control
El brazo impreso en 3D cuenta con cuatro actuadores mapeados individualmente en un rango de **0° a 360°** (con posición inicial y de reposo centrada en **180°**):

| ID | Articulación | Rango configurado | Posición central |
| :--- | :--- | :---: | :---: |
| `1` | **Base** | 0° – 360° | 180° |
| `2` | **Articulación** | 0° – 360° | 180° |
| `3` | **Elevación** | 0° – 360° | 180° |
| `4` | **Pinza** | 0° – 360° | 180° |

#### Funcionamiento técnico
* **Comunicación HTTP asíncrona:** Cada cambio en los deslizadores (`input[type="range"]`) envía una petición `GET` mediante `fetch()` al servidor de la ESP32 con el formato:
  ```text
  /servo?id=<1-4>&angulo=<0-360>
  ```
* **Control de tráfico (*Debounce* de 80 ms):** Se implementa un temporizador independiente por servomotor (`temporizadores`) para evitar saturar el servidor web de la ESP32 con múltiples peticiones simultáneas al deslizar rápidamente los controles.
* **Funciones auxiliares:**
  * **CENTRAR:** Restablece los 4 servomotores a `180°`, cancela temporizadores pendientes y sincroniza la posición con la ESP32.
  * **RECARGAR:** Refresca la interfaz web.
  * **Indicador de estado:** Muestra retroalimentación en tiempo real sobre el movimiento activo, la confirmación de envío o posibles errores de comunicación con la ESP32.

---

### 2. Firmware del Robot Móvil Diferencial (`robot_movil/robot_movil.ino`)

Firmware en **C++ (Arduino Framework para ESP32)** que implementa un robot móvil de tracción diferencial con operación dual (**Manual / Autónoma**), telemetría por **BLE (RemoteXY)**, fusión básica de sensores inerciales y evasión reactiva de obstáculos.

#### Hardware y asignación de pines

Para evitar colisiones y bloqueos en la lectura de sensores, el firmware separa físicamente los dispositivos I2C en los **dos buses independientes de la ESP32** (`Wire` y `Wire1` a 100 kHz con *timeout* de 10 ms):

| Componente | Interfaz / Bus | Pines ESP32 | Parámetros clave |
| :--- | :--- | :--- | :--- |
| **Puente H L298N (Motor Izq.)** | PWM (`ledc`) + GPIO | `ENA: 14`, `IN1: 27`, `IN2: 26` | PWM 5 kHz, resolución 8 bits |
| **Puente H L298N (Motor Der.)** | PWM (`ledc`) + GPIO | `ENB: 32`, `IN3: 25`, `IN4: 33` | PWM 5 kHz, resolución 8 bits |
| **Magnetómetro HMC5983** | I2C 0 (`Wire`) | `SDA: 21`, `SCL: 22` | Dirección `0x1E`, 75 Hz, lectura cada 30 ms |
| **Giroscopio MPU6050** | I2C 1 (`Wire1`) | `SDA: 18`, `SCL: 19` | Dirección `0x68`, lectura eje Z cada 40 ms |
| **Ultrasónico HC-SR04** | Digital (`pulseIn`) | `TRIG: 12`, `ECHO: 13` | Lectura cada 120 ms, *timeout* 8 ms |
| **Comunicación RemoteXY** | BLE interno ESP32 | Integrado | Nombre del dispositivo: `"RemoteXY"` |

#### Procesamiento de sensores
* **Rumbo (HMC5983):** Aplica un filtro pasa-bajos exponencial (`0.85 * nueva + 0.15 * previa`) sobre los ejes X/Y, compensación de declinación (`-0.078 rad`) y ajuste de calibración (`offsetBrujula = 216°`).
* **Velocidad angular (MPU6050):** Al iniciar (`setup`), toma 50 muestras en reposo para calcular el *offset* del eje Z (`gyroZOffset`) y aplica una banda muerta de `±1.5 °/s` para eliminar deriva por ruido.
* **Detección de obstáculos (HC-SR04):** Considera un obstáculo cuando la distancia medida está entre `2 cm` y `30 cm` (`DIST_OBSTACULO`). Exige **2 lecturas consecutivas confirmadas** (`contadorObstaculo >= 2`) para descartar falsos positivos.

#### Máquina de Estados Finitos (FSM)

Desde la app RemoteXY el usuario configura el **ángulo objetivo (°)** y la **distancia objetivo (cm, hasta 500 cm)** en modo manual, y al activar el interruptor `AUTO` el robot ejecuta el siguiente ciclo:

| Estado | Etiqueta en App | Comportamiento |
| :--- | :--- | :--- |
| `ESTADO_MANUAL` | `MANUAL` | Control directo mediante cruceta de 4 botones. Bloquea automáticamente el avance frontal si se detecta un obstáculo. |
| `ESTADO_ALINEAR` | `ALINEANDO` / `RETOMANDO` | Gira sobre su eje hasta quedar dentro de `±12°` del objetivo. Utiliza **pulsos PWM** (`75`–`85`) para vencer la fricción estática en ángulos cortos y exige `300 ms` de estabilidad antes de avanzar. |
| `ESTADO_AVANZAR` | `AVANZANDO` | Avanza a velocidad crucero (`85`) manteniendo el rumbo con un **controlador PD** (`Kp = 0.65`, `Kd = 0.05`) que combina el error angular de la brújula y la velocidad angular del giroscopio. Estima la distancia recorrida por odometría temporal (`32.0 cm/s`). |
| `ESTADO_EVADIR_GIRO` | `EVADIENDO OBSTACULO` | Ante un obstáculo confirmado, rota `+70°` respecto al rumbo objetivo (añadiendo `+45°` extra si el frente sigue bloqueado). |
| `ESTADO_EVADIR_RODEO` | `EVADIENDO OBSTACULO` | Avanza en el rumbo de evasión durante `1200 ms` con corrección PD (si detecta un nuevo bloqueo, desvía `+60°` adicionales) y luego vuelve a `ESTADO_ALINEAR` para retomar el trayecto original. |
| `ESTADO_META` | `META ALCANZADA` | Detiene ambos motores al completar la distancia objetivo. |

#### Mezcla diferencial y calibración
El movimiento se calcula combinando el avance longitudinal (`ejeY`) y la corrección de giro (`ejeX`) en el rango `[-100, 100]`, mapeado finalmente a PWM de 8 bits (`0–255`). El código incluye multiplicadores independientes por motor y sentido (`MULT_IZQ_ADEL`, `MULT_DER_ADEL`, `MULT_IZQ_ATRAS`, `MULT_DER_ATRAS`) para compensar diferencias mecánicas entre motores.

---

## Parámetros Ajustables para Puesta en Marcha

Al replicar el montaje físico del robot móvil, conviene calibrar las siguientes constantes al inicio de `robot_movil/robot_movil.ino`:

* `offsetBrujula`: Desfase angular para alinear el 0° con el norte real tras instalar los motores.
* `cmPorSegundo`: Velocidad lineal medida experimentalmente sobre la superficie de trabajo a `VEL_CRUCERO = 85`.
* `PWM_MIN_GIRO` / `PWM_MAX_GIRO`: Torque mínimo y máximo para girar según el peso total del chasis y la carga de la batería.
* `INVERTIR_GIRO_AUTO`: Cambiar a `true` si el robot corrige el rumbo en sentido opuesto al esperado.