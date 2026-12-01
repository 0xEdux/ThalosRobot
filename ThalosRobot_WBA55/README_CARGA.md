# Carga por terminal: STM32WBA55 de la PCB

Este Makefile compila **un Cortex-M33**, para el STM32WBA55CGU6.
Sustituye el Makefile generado de CubeMX. La compilacion usa los fuentes de
Core/Src, los drivers HAL locales, CMSIS-RTOS2, FreeRTOS con el puerto
ARM_CM33_NTZ/non_secure y heap_4. Tambien compila VL6180X.c, AMG88X.c e i2c_bus.c.
El hecho de compilar un driver no significa que las tareas ya lo utilicen.

Desde esta carpeta:

```sh
cd /Users/duffed/Desktop/ThalosRobot/ThalosRobot_WBA55
make -j8
make probe
make connect
make flash
```

Se localizan automaticamente las herramientas de STM32CubeIDE instaladas en
macOS. Tambien se pueden definir TOOLCHAIN_BIN y CUBE_PROGRAMMER_BIN.
El ELF se guarda en build-cli/ThalosRobot_WBA55.elf y comienza en 0x08000000.
Tambien se generan BIN, HEX y MAP. build-cli/ es independiente del build/
que traia el clon.

make flash compila y ejecuta una sola sesion de CubeProgrammer: conecta por
SWD, carga el ELF, verifica y reinicia. Evita la segunda conexion que habia
entre la comprobacion inicial y la carga. No cambia option bytes.

La comprobacion automatica del ID de familia 0x492 se hace con make connect.
make flash no abre una conexion separada para comprobar ese ID antes de
escribir: usarlo con la placa WBA55 identificada. El firmware compilado es
para WBA55; no cargarlo en la NUCLEO H755.

```sh
make run       # Reiniciar el STM32
make size      # Ver uso de memoria
make clean     # Borrar solo build-cli/
make help
```

La conexion predeterminada usa SWD_FREQ=100, CONNECT_MODE=UR y RESET=HWrst.
Requiere el cable NRST del ST-LINK conectado a H3 pin 2 (RST/BTN).
Con varios ST-LINK, usar SERIAL=numero_del_STLINK.
Para una conexion sin NRST, indicar CONNECT_MODE=NORMAL RESET=SWrst.

La aplicacion y las asignaciones de pines de este clon se conservan: las
impresiones salen por LPUART1, no necesariamente por los pines del proyecto
ThalosPruebasPCB. Las fuentes y la configuracion RTOS no se cambian al sustituir
este Makefile.
