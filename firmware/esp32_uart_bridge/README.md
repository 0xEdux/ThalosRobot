# STM32 -> ESP32 -> terminal USB

Puente UART para ESP32-WROOM-32 (`esp32dev`, `espressif32@6.12.0`). Recibe
por UART2 y copia los bytes al USB de la ESP32 a 115200, 8N1. Muestra todo lo
que el STM transmita: motores, radares, heartbeat y mensajes de diagnostico.
No espera el encabezado de la matriz termica ni interpreta sus lecturas.

## Cableado del proyecto WBA55 actual

El codigo en `ThalosRobot_WBA55/Core/Src/app_freertos.c` envia `UART_Print()`
por `hlpuart1`. En `Core/Src/stm32wbaxx_hal_msp.c` y en el `.ioc` actual,
LPUART1_TX esta asignado a **PA2**; LPUART1_RX esta en PA10.

Con las placas sin alimentacion, conecta:

| STM32WBA55 | ESP32-WROOM-32 |
| --- | --- |
| PA2 / LPUART1_TX | GPIO16 / RX2 |
| GND | GND |

Usa niveles de senal de 3.3 V y alimenta cada placa por su propio USB.
GPIO17 no necesita conexion: el programa no envia comandos al STM.
USART1/PB12 esta asignado al primer radar en este proyecto, y USART2 al
segundo; el texto de diagnostico sale por LPUART1.

Si usas el proyecto H755, `UART_Print()` utiliza USART3: su TX configurado es
PD8. Conecta el TX de esa salida a GPIO16 y conserva GND comun y 115200, 8N1.

## Compilar y cargar la ESP32

```sh
cd /Users/duffed/Desktop/ThalosRobot/firmware/esp32_uart_bridge
/Users/duffed/.platformio/penv/bin/platformio run
/Users/duffed/.platformio/penv/bin/platformio device list
/Users/duffed/.platformio/penv/bin/platformio run --target upload --upload-port /dev/cu.usbserial-0001
/Users/duffed/.platformio/penv/bin/platformio device monitor --port /dev/cu.usbserial-0001 --baud 115200 --dtr 0 --rts 0
```

El puerto mostrado es un ejemplo usado antes con esta ESP32. Identifica el
puerto actual con `device list` y reemplazalo en los dos comandos siguientes.
Cierra el monitor con Ctrl+C antes de cargar. Esta carpeta se compila de forma
independiente del Makefile del STM; `platformio run` no carga ninguna placa.

## Que muestra

El firmware de la ESP32 no genera mediciones ni mensajes propios. Tras el
arranque, solo muestra los bytes que llegan de la UART del STM. La captura
normal puede contener las lineas `A: rpm=... | B: rpm=...`, los objetivos
`T1 x=... y=... v=... src=...`, `Heartbeat!!` y avisos de falta de datos.
Esas etiquetas describen el formato del STM, no lecturas de ejemplo.

Para agregar nuevos datos, imprimelos desde el STM mediante `UART_Print()`:
apareceran por USB sin cambiar este receptor. Las unidades y cualquier calculo
de distancia pertenecen al mensaje del STM. El puente no reinterpreta los bytes.

Los firmwares termicos y Firebase originales de `thalos-web` permanecen
intactos. Este programa es una alternativa local para ver toda la consola;
no incluye WiFi, Firebase ni credenciales.
