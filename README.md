# Péndulo con Motor DC - Control de Velocidad, Aceleración y Posición

Proyecto de la materia de **Microcontroladores** que implementa un sistema tipo
péndulo accionado por un **motor DC** y controlado con **ESP32** en **C++**.

El sistema permite controlar la velocidad, la aceleración y la posición del
motor, además de ejecutar diferentes secuencias de movimiento. Cuenta con un
**sensor de corriente** y un **sensor de posición inicial** (referencia de
origen), y muestra en **gráficas** el movimiento esperado, el movimiento real y
el consumo de corriente.

## Objetivo

Diseñar e implementar un sistema de control para un motor DC que permita
comparar el comportamiento esperado contra el real, y analizar el consumo de
corriente durante cada tipo de movimiento.

### Características principales

- Control de velocidad
- Control de aceleración (rampas)
- Control de posición
- Secuencias de movimiento programadas
- Sensor de corriente para medir el consumo del motor
- Sensor de posición inicial (homing)
- Gráficas de posición esperada vs. real y de corriente

## Estructura del repositorio

```
├── .vscode/               # Configuración del editor (VS Code)
├── Control_Velocidad/     # Control de velocidad del motor
├── Control_aceleracion/   # Control con rampas de aceleración
├── Control_de_posicion/   # Control de posición del péndulo
├── Control_secuencias/    # Secuencias de movimiento programadas
├── build/                 # Archivos generados al compilar
├── sdkconfig              # Configuración del entorno de compilación
└── README.md
```
## Hardware requerido

| Componente | Cantidad | Descripción |
|---|---|---|
| ESP32 | 1 | Microcontrolador principal |
| Motor DC [JGA25-370 ]  | 1 | Actuador del péndulo |
| Sensor de corriente [ACS712] | 1 | Mide el consumo del motor |
| Sensor de posición inicial [Sensor lacer y receptor lacer ] | 1 | Referencia de origen (homing) del péndulo |
| Puente H [BTS7960 40A ] | 1 | Control de giro del motor y velocidad |
| Fuente de alimentación [12v ] | 1 | Alimentación del motor |
| Estructura del péndulo | 1 | Brazo y soporte mecánico |

## Software y dependencias

- ESP-IDF versión 
- VS Code + extensión de Espressif + teleplot (Visualizador de graficos)

## Compilación y carga

```bash
git clone https://github.com/usuario/repositorio.git
cd repositorio/Control_Velocidad   # entrar a la carpeta del módulo
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

## Conexiones

| Señal | Pin ESP32 | Conectado a |
|---|---|---|
| PWM | GPIO [ ] | Entrada de velocidad del driver (ENA / PWM) |
| Dirección 1 | GPIO [ ] | Entrada IN1 del driver |
| Dirección 2 | GPIO [ ] | Entrada IN2 del driver |
| Encoder canal A | GPIO [ ] | Salida A del encoder |
| Encoder canal B | GPIO [ ] | Salida B del encoder |
| Sensor de corriente | GPIO [ ] (ADC) | Salida analógica del sensor [ACS712 / INA219] |
| Sensor de posición inicial | GPIO [ ] | Salida del sensor de origen |
| Alimentación lógica | 3.3 V / 5 V | VCC de sensores y encoder |
| Tierra común | GND | GND del driver, sensores y fuente |

> **Importante:** todas las tierras (GND) deben estar unidas para que las
> señales tengan la misma referencia.

// Laser KY-008
#define PIN_LASER       22
#define PIN_RECEPTOR    23

// Puente H BTS7960 / IBT-2
#define PIN_RPWM        25
#define PIN_LPWM        26
#define PIN_ENABLE      27

// Encoder incremental
#define PIN_ENC_A       32
#define PIN_ENC_B       33

// LED integrado
#define PIN_LED         2
#define LED_ACTIVO      1
#define LASER_ACTIVE_LEVEL          0

#define LASER_MUESTRAS              5
#define LASER_INTERVALO_MS          2

#define ADC_R_IS_CHANNEL        ADC_CHANNEL_6    // GPIO34
#define ADC_L_IS_CHANNEL        ADC_CHANNEL_7    // GPIO35

#define IS_ATTEN                ADC_ATTEN_DB_0

## Módulos de control

### Control de velocidad
Este control p

### Control de aceleración
Cómo se generaan

### Control de posición
Se selecciona una posicion a la que se quiere dejar el pendulo y se queda en esa posicion

### Control de secuencias
Se tienen definidas diferentes secuencias de movimiento dentro de las cuales se incluye constante (Velocidad constante), rampa, trapezoidal, senoidal, escalonado, exponencial, gaussiano, sierra y ruido. 

### Control de Torque

## Conexiones

| Señal | Pin ESP32 | Conectado a |
|---|---|---|
| PWM | GPIO X | Driver IN1 |
| Dirección | GPIO X | Driver IN2 |
| Encoder A | GPIO X | Encoder canal A |

(Opcional: agrega un diagrama de conexiones como imagen.)

## Resultados

Capturas, gráficas de respuesta, fotos del montaje o un enlace a un video.

## Autores

- Victor Manuel Hernandez Ortega – [@manuel08hdz04-github](https://github.com/manuel08hdz04)
- César Octavio Ríos Tinoco – [@CORT2004-github]((https://github.com/CORT2004))
  
## Licencia

MIT / uso académico / la que corresponda.
