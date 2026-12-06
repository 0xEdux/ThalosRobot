# ThalosRobot

Firmware del robot Thalos: control de motores, frenado por proximidad y detección experimental de personas combinando radares LD2450 con una matriz térmica AMG8831. El STM32 envía la telemetría por UART a una ESP32-C6, que la publica en Firebase para consultarla desde la página web.

El firmware de trabajo está en **`ThalosRobot_WBA55`**, para el **STM32WBA55CGU6**, con STM32 HAL y FreeRTOS. Esta versión realiza avance recto con frenado por VL y LD; el seguimiento de línea no está activo.

## Arquitectura

```mermaid
flowchart LR
    VL[3 sensores VL6180X] -->|I2C| STM[STM32WBA55]
    AMG[Matriz AMG8831 de 8 × 8] -->|I2C| STM
    LD[2 radares LD2450] -->|UART con DMA| STM
    STM -->|PWM y dirección| MOT[Motores con encoders]
    MOT -->|Pulsos de encoder| STM
    STM -->|USART1 · 115200 baudios| ESP[ESP32-C6]
    ESP -->|WiFi y HTTPS| FB[Firebase Realtime Database]
    FB --> WEB[Página web de telemetría]
```

El STM32 decide el frenado localmente. La conexión WiFi y Firebase se gestionan en la ESP32-C6.

## Estructura del repositorio

| Ruta | Contenido |
| --- | --- |
| [ThalosRobot_WBA55](ThalosRobot_WBA55/) | Firmware actual del STM32WBA55, configuración CubeMX y compilación por Make |
| [Core/Src](ThalosRobot_WBA55/Core/Src/) y [Core/Inc](ThalosRobot_WBA55/Core/Inc/) | Aplicación, control de motores, drivers y fusión de sensores |
| [tools](ThalosRobot_WBA55/tools/) | Localización del compilador y carga mediante STM32CubeProgrammer |
| [firmware/esp32_uart_bridge](firmware/esp32_uart_bridge/) | Puente UART → WiFi → Firebase para ESP32-C6, con PlatformIO y Arduino |
| [firmware/.env.example](firmware/.env.example) | Plantilla de configuración local del puente |
| [ThalosRobot_H755](ThalosRobot_H755/) | Proyecto separado para STM32H755, con carpetas CM4 y CM7 |

El código de la página web no forma parte de este repositorio.

## Compilar y cargar el STM32

Se necesitan Python 3, Make, el compilador `arm-none-eabi-gcc`, STM32CubeProgrammer y un ST-LINK para cargar el firmware. También se puede abrir el proyecto WBA55 desde STM32CubeIDE.

Desde la raíz del repositorio:

```sh
cd ThalosRobot_WBA55
make -j8
```

Los archivos `.elf`, `.hex` y `.bin` se generan en `ThalosRobot_WBA55/build-cli/`.

Para cargarlo, desde esa misma carpeta:

```sh
make probe
make connect
make flash
```

`make flash` compila, programa, verifica y reinicia el microcontrolador. Al reiniciar, el robot puede avanzar cuando los VL y LD confirman el camino despejado; haz la primera comprobación con las ruedas levantadas.

La conexión SWD utiliza PA13/SWDIO, PA14/SWCLK, GND, referencia de tensión y NRST. La configuración de carga predeterminada conecta bajo reset (`CONNECT_MODE=UR`, `RESET=HWrst`) a `SWD_FREQ=100`, por lo que requiere NRST conectado.

[find_tool.py](ThalosRobot_WBA55/tools/find_tool.py) busca las herramientas en el `PATH` y en la instalación de STM32CubeIDE de macOS. Para otras ubicaciones, `TOOLCHAIN_BIN` y `CUBE_PROGRAMMER_BIN` deben apuntar a las carpetas que contienen los ejecutables correspondientes.

| Comando | Función |
| --- | --- |
| `make size` | Mostrar el uso de memoria |
| `make run` | Reiniciar el STM32 |
| `make clean` | Borrar `build-cli/` |
| `make help` | Consultar comandos y opciones de conexión |

## Conexiones del firmware actual

Los nombres TX/RX de esta tabla se refieren al STM32. Conecta TX con RX del otro dispositivo y comparte GND. Las señales del microcontrolador trabajan a 3.3 V.

| Función | Pines del STM32 | Configuración |
| --- | --- | --- |
| I2C1 compartido por VL y matriz | SDA PB3, SCL PA15 | Bus I2C |
| LD2450 1, LPUART1 | RX PA10, TX PA2 | 256000 baudios, 8N1 |
| LD2450 2, USART2 | RX PB8, TX PA12 | 256000 baudios, 8N1 |
| Telemetría hacia ESP32, USART1 | TX PB12, RX PA8 | 115200 baudios, 8N1 |
| Motor A | PWM PA0/TIM3_CH3, IN1 PA5, IN2 PA6 | Encoder PB5 |
| Motor B | PWM PB9/TIM3_CH4, IN1 PB7, IN2 PC13 | Encoder PB6 |

Los tres VL arrancan en `0x29` y se habilitan por separado para asignarles direcciones distintas. Las direcciones siguientes son de **7 bits**:

| Posición física del VL | Dirección final | CE | Interrupción | Nombre del conector en el código |
| --- | --- | --- | --- | --- |
| Centro | `0x30` | PB14 | PB1 | `VL_LEFT` |
| Izquierdo | `0x32` | PA9 | PB0 | `VL_CENTER` |
| Derecho | `0x31` | PA7 | PB2 | `VL_RIGHT` |

La correspondencia entre posición física y nombre del conector se conserva así en la PCB y en el firmware. Para cambiarla, revisa [main.h](ThalosRobot_WBA55/Core/Inc/main.h) y las tareas VL de [app_freertos.c](ThalosRobot_WBA55/Core/Src/app_freertos.c).

La AMG8831 comparte SDA y SCL. El driver prueba `0x68` y `0x69`; AD0 determina la dirección del módulo. La lectura térmica es periódica y no requiere conectar su pin INT.

## Movimiento y frenado por VL

El control de motores combina una tabla de caracterización con control PI y realimentación de los encoders. Las referencias actuales de avance son A = −100 RPM y B = 102.5 RPM; el signo selecciona el sentido de giro.

| Condición | Respuesta |
| --- | --- |
| VL central a 100 mm o menos | Detener ambos motores |
| Cualquier VL lateral a 100 mm o menos | Reducir las referencias al 80 % |
| Cualquier VL lateral a 50 mm o menos | Detener ambos motores |
| Camino nuevamente despejado | Reanudar automáticamente tras confirmar lecturas nuevas |
| Fallo I2C, ausencia de lectura o dato caducado | Mantener el robot detenido |

Para reanudar se necesitan dos lecturas nuevas despejadas de cada VL: centro por encima de 110 mm y laterales por encima de 60 mm. Los laterales mantienen la reducción de velocidad hasta superar 110 mm. Estos márgenes evitan cambios continuos al estar justo en el umbral.

El arranque también espera esa confirmación. Una lectura de control caduca a los 500 ms. En la política actual, los códigos ópticos 7, 13 y 15 se interpretan como ausencia de retorno o fuera de alcance; 12 y 14, como objeto demasiado cercano. El error 11 solo permite conservar temporalmente una lectura previa fiable mientras avanza, con velocidad reducida y sin renovar su antigüedad; no permite reanudar desde parado.

Estas decisiones están en `VlSpeedFactor()` dentro de [app_freertos.c](ThalosRobot_WBA55/Core/Src/app_freertos.c). Un `HAL=0` indica que la operación de comunicación terminó correctamente; el campo `err` informa por separado del resultado óptico del VL.

## Frenado por LD a 2 metros

Cualquier objetivo de cualquiera de los dos LD2450 a menos de **2000 mm** detiene ambos motores. Se usa la distancia radial `sqrt(x² + y²)` desde cada radar, con las coordenadas originales de sus tramas, para que el filtrado o la fusión no retrasen la parada. No se exige confirmación de la matriz térmica para frenar.

El robot reanuda cuando ambos LD confirman dos tramas nuevas consecutivas sin objetivos dentro de ese radio, siempre que los VL también permitan avanzar. Un objetivo a 2000 mm o más queda fuera de la zona de frenado. Una trama válida sin objetivos también permite confirmar que el área está despejada.

Al arrancar, espera datos de ambos radares. Si alguno deja de enviar tramas durante más de 300 ms, se detiene hasta recuperar lecturas recientes y confirmar el despeje. Recibir datos del otro radar no renueva la fecha del que falta.

El umbral y los tiempos se ajustan en [ld_brake.h](ThalosRobot_WBA55/Core/Inc/ld_brake.h). El control de motores aplica conjuntamente las condiciones VL y LD, sin cambiar las ganancias PI.

## Radares y matriz térmica

Los dos LD2450 se reciben mediante DMA. Sus objetivos se asocian y filtran con Kalman para obtener posiciones y velocidades combinadas. La matriz aporta 64 temperaturas a 10 cuadros por segundo.

La fusión supone que los radares y la matriz miran al mismo frente, con la matriz aproximadamente centrada entre ambos. Busca una zona de al menos dos píxeles contiguos que esté 3 °C por encima de la mediana térmica y la compara con la dirección de un objetivo del radar. Para confirmar exige coincidencia durante al menos 400 ms y tres cuadros térmicos nuevos, además de comprobar la antigüedad y sincronización de los datos.

| Estado UART | Significado |
| --- | --- |
| `datos_insuficientes` | Faltan datos recientes o compatibles en tiempo |
| `sin_indicios` | Hay datos recientes, sin evidencia de radar ni zona caliente |
| `candidato` | Hay indicios, pero todavía no una coincidencia persistente |
| `persona_probable` | Radar y zona térmica coinciden de forma persistente |

`persona=1` expresa una **persona probable**, no una identificación garantizada: una fuente caliente y otro objeto en la misma dirección pueden producir coincidencias. Los parámetros y la orientación de la matriz requieren ajuste con pruebas físicas.

Los umbrales, campo de visión, giro y espejo se configuran en [person_fusion.h](ThalosRobot_WBA55/Core/Inc/person_fusion.h). Esta clasificación se envía por UART; el frenado de los motores depende de los VL y de la proximidad reportada por los LD.

## Telemetría UART

La salida USART1 incluye motores, motivo de frenado, distancias VL, objetivos LD, matriz térmica y estado de fusión. Ejemplos ilustrativos:

```text
Motores: A=99.0 RPM | B=102.0 RPM | objetivo A=100.0 B=102.5 | PWM A=120 B=125 | VL=libre sensor=- | LD=libre radar=0
VL Centro: 153 mm | edad=182 ms
LD: R1=OK R2=OK | blancos=1 | edad=10 ms | x,y=mm v=mm/s
T1 x=200 y=3000 v=120 src=3
Fusion: estado=persona_probable | persona=1 radar=1 calor=1 coincide=1 | col_ld=4 zonas=0x10 fondo_cc=2000 confirma=400 ms
```

- `VL` describe la decisión de movimiento, por ejemplo `libre`, `lento`, `obstaculo`, `confirmando_despejado`, `lectura_invalida` o `fallo_i2c`; `sensor` identifica el VL asociado.
- `LD` indica `libre`, `objetivo_cercano`, `sin_datos`, `lectura_caducada` o `confirmando_despejado`; `radar=1` o `radar=2` identifica el LD asociado y `radar=0` indica que no hay uno asociado. El robot necesita permiso de ambos controles, VL y LD.
- `edad` indica los milisegundos transcurridos desde la lectura.
- En los objetivos LD, `src=1` corresponde al primer radar, `src=2` al segundo y `src=3` a ambos.
- La línea `AMG8831 seq=... age=... pixels_cc=[...]` contiene las 64 temperaturas en centésimas de °C: `2500` equivale a 25 °C.
- En `Fusion`, `col_ld` usa columnas de 0 a 7, o −1 si no hay asociación; `zonas` es una máscara de columnas calientes y `fondo_cc` está en centésimas de °C.

## Puente ESP32-C6 y Firebase

Instala PlatformIO y prepara la configuración desde la raíz del repositorio:

```sh
cp firmware/.env.example firmware/.env.local
```

Completa el archivo local con WiFi, URL de Realtime Database, API key, correo y contraseña de Firebase Authentication, UID esperado e identificador del robot. El usuario de Firebase debe tener permiso para escribir en `/telemetry/devices/<THALOS_DEVICE_ID>/uart/`. `firmware/.env.local` está excluido de Git; conserva las credenciales únicamente en tu configuración local.

Para compilar, cargar y abrir la terminal:

```sh
cd firmware/esp32_uart_bridge
pio run -e esp32c6_gpio17_usb
pio run -e esp32c6_gpio17_usb -t upload
pio device monitor -b 115200
```

El entorno predeterminado recibe del STM32 en **GPIO17** y usa el conector USB nativo ESP32C6 para carga y consola. GPIO17 debe quedar libre de la salida TX del puente USB-UART de la placa; cambiar de conector USB no desconecta físicamente esa salida. El entorno alternativo `esp32c6_usb` recibe en **GPIO6** y requiere conectar allí el TX del STM32. Revisa [platformio.ini](firmware/esp32_uart_bridge/platformio.ini) antes de elegir el entorno.

Para comprobar únicamente la compilación sin credenciales, desde la carpeta del puente:

```sh
THALOS_BUILD_CHECK=1 pio run -e esp32c6_gpio17_usb
```

Ese modo no genera una configuración operativa para conectarse a Firebase.

El puente publica fragmentos UART, estadísticas y un latido en `uart/chunks`, `uart/status` y `uart/heartbeat`, bajo la ruta del dispositivo. Las líneas de fusión viajan como texto junto con el resto de mensajes para la terminal web.

## Diagnóstico rápido

| Síntoma | Qué revisar |
| --- | --- |
| Solo aparece el latido en la web | El latido confirma la conexión ESP32 → Firebase; comprueba por separado el arranque del STM32, su TX y el RX configurado en la ESP32 |
| Hay UART, pero los motores no arrancan | Consulta `VL=...`, `sensor`, `LD=...`, `radar` y las lecturas; puede estar esperando confirmación de despejado, detectando un obstáculo o rechazando datos |
| Todos los sensores I2C fallan | Comprueba alimentación regulada de 3.3 V, GND, SDA/SCL y el estado del bus |
| La matriz conserva una lectura vieja | Comprueba `seq`, `age` y si siguen llegando cuadros nuevos del STM32 |
| Firebase rechaza la escritura | Revisa credenciales, UID esperado, identificador del dispositivo y reglas de Realtime Database |
| La web muestra bytes descartados | Revisa las estadísticas del puente y la conexión WiFi; la cola de envío puede llenarse |

## Archivos principales

| Archivo | Responsabilidad |
| --- | --- |
| [app_freertos.c](ThalosRobot_WBA55/Core/Src/app_freertos.c) | Tareas, frenado VL + LD, integración de sensores y telemetría |
| [main.c](ThalosRobot_WBA55/Core/Src/main.c) | Arranque, periféricos y callbacks |
| [motor.c](ThalosRobot_WBA55/Core/Src/motor.c) | Caracterización y control PI de motores |
| [VL6180X.c](ThalosRobot_WBA55/Core/Src/VL6180X.c) | Inicialización, direccionamiento y lectura de los VL |
| [AMG88X.c](ThalosRobot_WBA55/Core/Src/AMG88X.c) | Lectura de la matriz térmica |
| [LD2450.c](ThalosRobot_WBA55/Core/Src/LD2450.c) y [ld2450_kalman.c](ThalosRobot_WBA55/Core/Src/ld2450_kalman.c) | Recepción de radares y filtrado de objetivos |
| [ld_brake.c](ThalosRobot_WBA55/Core/Src/ld_brake.c) | Frenado por distancia LD y confirmación de despeje |
| [person_fusion.c](ThalosRobot_WBA55/Core/Src/person_fusion.c) | Asociación entre objetivos LD y zonas térmicas |
| [main.cpp del puente](firmware/esp32_uart_bridge/main.cpp) | Captura UART y publicación en Firebase |
