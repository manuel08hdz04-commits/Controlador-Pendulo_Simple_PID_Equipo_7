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
- **Posición inicial:** un láser y un receptor forman una barrera óptica. Cuando
  el péndulo interrumpe el haz, el sistema detecta el origen y reinicia el
  conteo del encoder a cero.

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
| Encoder incremental (canales A y B) | 1 | Acoplado al eje del motor; mide posición y velocidad |

## Software y dependencias

- ESP-IDF versión 
- VS Code + extensión de Espressif + teleplot (Visualizador de graficos)
- Lenguaje: C++
- Graficacion: Teleplot

## Compilación y carga

```bash
git clone https://github.com/usuario/repositorio.git
cd repositorio/Control_Velocidad   # entrar a la carpeta del módulo
idf.py set-target esp32
idf.py build
idf.py -p COMx flash monitor
```

## Conexiones

### Driver de motor (BTS7960 / IBT-2)

| Señal | Pin ESP32 | Conectado a |
|---|---|---|
| RPWM | GPIO 25 | RPWM del driver (giro en un sentido) |
| LPWM | GPIO 26 | LPWM del driver (giro en sentido contrario) |
| ENABLE | GPIO 27 | R_EN y L_EN del driver (habilitación) |

### Encoder incremental

| Señal | Pin ESP32 | Conectado a |
|---|---|---|
| Canal A | GPIO 32 | Salida A del encoder |
| Canal B | GPIO 33 | Salida B del encoder |

### Sensor de posición inicial (láser + receptor)

| Señal | Pin ESP32 | Conectado a |
|---|---|---|
| Láser | GPIO 22 | Módulo láser (emisor) |
| Receptor | GPIO 23 | Módulo receptor (detecta el haz) |

### Indicador

| Señal | Pin ESP32 | Conectado a |
|---|---|---|
| LED | GPIO 2 | LED integrado de la placa (activo en nivel alto) |

| Alimentación lógica | 3.3 V / 5 V | VCC de sensores y encoder |
| Tierra común | GND | GND del driver, sensores y fuente |

> **Importante:** todas las tierras (GND) deben estar unidas para que las
> señales tengan la misma referencia.


## Módulos de control

### Control de velocidad


### Control de aceleración


### Control de posición
Se selecciona una posicion a la que se quiere dejar el pendulo y se queda en esa posicion hasta que se seleccione otra indicacion u otra posición

### Control de secuencias
Se tienen definidas diferentes secuencias de movimiento dentro de las cuales se incluye constante (Velocidad constante), rampa, trapezoidal, senoidal, escalonado, exponencial, gaussiano, sierra y ruido. 

### Control de Torque
El torque se calcula mediante la datasheet del motor del cual utilizamos la relación entre el torque de bloqueo (Stall Torque) y la corriente de bloqueo (Stall Current).

La fórmula es:

K_t= T_bloqueo/I_bloqueo

Lo que nos da con referencia a nuestro motor
![Tabla de Nuestro motor](Imagenes/Tabla%20de%20trabajo%20del%20motor.jpeg)

Convertir el torque a N·m

5.2*0.0980665=0.5099 N m

Calcular K_t

K_t = 0.5099/2.2 = 0.2318 N·m/A

## Resultados

El sistema grafica en tiempo real tres señales durante cada prueba:

- **Movimiento esperado:** la referencia que el controlador intenta seguir.
- **Movimiento real:** la posición o velocidad medida con el encoder.
- **Consumo de corriente:** la corriente que demanda el motor.

### PWM y Corriente
![Gráfica de PWM y Corriente](Imagenes/PWM%20y%20corriente.jpeg)

Relación entre el ciclo de trabajo del PWM aplicado al motor y la corriente
que demanda. [Comenta los picos, por ejemplo en arranques o inversiones de giro.]

### Corriente Referencia y Corriente Real
![Gráfica de Corriente de referencia y Real](Imagenes/Corriente%20de%20referencia%20y%20real.jpeg)

### Torque Estimado y Torque de referencia
![Gráfica de Torque Estimado y Torque de Referencia](Imagenes/Torque%20estimado%20y%20referencia.jpeg)

### Posicion
![Gráfica de Posición](Imagenes/Posici%C3%B3n.jpeg)
Comparación entre la posición de referencia y la posición real medida con el
encoder.

### Demostración
[Enlace al video de funcionamiento](https://drive.google.com/drive/folders/1PTVuMyjUV2uY_PtGUl1CQoZGMosqMimd?usp=sharing)

## Autores

- Victor Manuel Hernandez Ortega – [@manuel08hdz04-github](https://github.com/manuel08hdz04)
- César Octavio Ríos Tinoco – [@CORT2004-github]((https://github.com/CORT2004))
  
## Licencia

Proyecto de uso academico
