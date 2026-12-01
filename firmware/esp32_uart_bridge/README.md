# STM32 USART1 -> ESP32-C6 -> terminal USB

La ESP32-C6 copia al USB todos los bytes que recibe del STM, sin interpretar
ni agregar datos. El STM conserva sus mensajes originales de RPM de motores,
coordenadas de radares fusionadas y heartbeat mediante `UART_Print()` por USART1.
No se agregan tareas de sensores, calculos de distancia ni control de motores.

## Cableado

- STM PB12 / USART1_TX -> ESP32-C6 GPIO6.
- GND del STM -> GND de la ESP32-C6.
- PA8 es USART1_RX del STM; este puente solo recibe, asi que no necesita retorno.
- GPIO7 de la ESP32 queda sin cable. No usar GPIO16/17 para este enlace.
- Cada placa se alimenta por su USB; usar niveles de senal de 3.3 V.
- La computadora se conecta al USB rotulado **ESP32C6**.

## Compilar y cargar la ESP32-C6

Configuracion: `esp32-c6-devkitc-1`, `espressif32@8.0.0`, Arduino,
USB Serial/JTAG nativo y UART1 del ESP a 115200 8N1. Entrada con buffer de 4096 bytes.

```sh
cd /Users/duffed/Desktop/ThalosRobot/firmware/esp32_uart_bridge
/Users/duffed/.platformio/penv/bin/platformio run
/Users/duffed/.platformio/penv/bin/platformio device list
```

Puerto observado: `/dev/cu.usbmodem101`. Si cambia, usar el nombre de `device list`.

```sh
/Users/duffed/.platformio/penv/bin/platformio run --target upload --upload-port /dev/cu.usbmodem101
/Users/duffed/.platformio/penv/bin/platformio device monitor --port /dev/cu.usbmodem101 --baud 115200 --dtr 0 --rts 0
```

Cerrar el monitor con Ctrl+C antes de cargar. Si hace falta entrar manualmente en
modo de carga, mantener BOOT, pulsar y soltar RESET, soltar BOOT y listar el puerto.

## Estado del STM

Se retiraron las adiciones de telemetria individual de radar y los ajustes hechos
para aislar los motores. Las llamadas de inicializacion de VL6180X se restauraron
exactamente al respaldo inicial, por indicacion del usuario. Sus errores originales
de compilacion quedan pendientes para despues. Los mensajes originales por USART1
se conservan; este puente no cambia la logica del carrito.

Compilar no carga ninguna placa. El firmware STM y el ESP32 se cargan por separado.
