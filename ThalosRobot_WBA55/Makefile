# ThalosRobot_WBA55: STM32WBA55CGU6 / un Cortex-M33 / FreeRTOS CMSIS-RTOS2.
# Compilacion independiente de los archivos generados en Debug/ y Release/.
.DEFAULT_GOAL := all
.DELETE_ON_ERROR:

PYTHON ?= python3
CC := $(shell "$(PYTHON)" tools/find_tool.py gcc)
OBJCOPY := $(shell "$(PYTHON)" tools/find_tool.py objcopy)
SIZE := $(shell "$(PYTHON)" tools/find_tool.py size)
PROGRAMMER = $(shell "$(PYTHON)" tools/find_tool.py programmer)

BUILD := build-cli
TARGET := $(BUILD)/ThalosRobot_WBA55
LINKER_SCRIPT := STM32WBA55xx_FLASH.ld
FREERTOS := Middlewares/Third_Party/FreeRTOS/Source
PORT := $(FREERTOS)/portable/GCC/ARM_CM33_NTZ/non_secure
HAL := Drivers/STM32WBAxx_HAL_Driver

CPU := -mcpu=cortex-m33 -mthumb -mfpu=fpv5-sp-d16 -mfloat-abi=hard
CPPFLAGS += -DDEBUG -DUSE_HAL_DRIVER -DSTM32WBA55xx \
    -ICore/Inc -I$(HAL)/Inc -I$(HAL)/Inc/Legacy \
    -IDrivers/CMSIS/Device/ST/STM32WBAxx/Include -IDrivers/CMSIS/Include \
    -I$(FREERTOS)/include -I$(PORT) -I$(FREERTOS)/CMSIS_RTOS_V2 \
    -IMiddlewares/Third_Party/CMSIS/RTOS2/Include
CFLAGS += $(CPU) -std=gnu11 -Og -g3 -Wall \
    -ffunction-sections -fdata-sections -fstack-usage \
    -MMD -MP --specs=nano.specs
ASFLAGS += $(CPU) -g3 -x assembler-with-cpp -MMD -MP --specs=nano.specs
LDFLAGS += $(CPU) -T$(LINKER_SCRIPT) \
    --specs=nosys.specs --specs=nano.specs -static \
    -Wl,--gc-sections -Wl,-Map=$(TARGET).map -u _printf_float
LDLIBS += -Wl,--start-group -lc -lm -Wl,--end-group

C_SOURCES := $(wildcard Core/Src/*.c) $(wildcard $(HAL)/Src/*.c) \
    $(wildcard $(FREERTOS)/*.c) \
    $(FREERTOS)/CMSIS_RTOS_V2/cmsis_os2.c \
    $(PORT)/port.c $(PORT)/portasm.c \
    $(FREERTOS)/portable/MemMang/heap_4.c
ASM_SOURCES := $(wildcard startup*.s Core/Startup/*.s)
OBJECTS := $(addprefix $(BUILD)/,$(C_SOURCES:.c=.o)) \
    $(addprefix $(BUILD)/,$(ASM_SOURCES:.s=.o))
DEPS := $(OBJECTS:.o=.d)

# Requiere SWDIO, SWCLK, GND, referencia/alimentacion y NRST conectado.
# Conexion bajo reset a 100 kHz para el montaje actual.
SWD_FREQ ?= 100
CONNECT_MODE ?= UR
RESET ?= HWrst
SERIAL ?=
WBA_PROGRAMMER = "$(PYTHON)" tools/stm32_programmer.py --programmer "$(PROGRAMMER)" \
    --freq "$(SWD_FREQ)" --mode "$(CONNECT_MODE)" --reset "$(RESET)" $(if $(SERIAL),--serial "$(SERIAL)")

.PHONY: all flash probe connect run boot-flash size clean help check-toolchain check-programmer
all: $(TARGET).elf $(TARGET).bin $(TARGET).hex

check-toolchain:
	@test -n "$(CC)" -a -x "$(CC)" || { echo "No encuentro GCC de ARM. Revisa STM32CubeIDE o TOOLCHAIN_BIN." >&2; exit 1; }
	@test -n "$(OBJCOPY)" -a -x "$(OBJCOPY)" || { echo "No encuentro arm-none-eabi-objcopy." >&2; exit 1; }
	@test -n "$(SIZE)" -a -x "$(SIZE)" || { echo "No encuentro arm-none-eabi-size." >&2; exit 1; }

check-programmer:
	@test -n "$(PROGRAMMER)" -a -x "$(PROGRAMMER)" || { echo "No encuentro STM32_Programmer_CLI. Revisa CubeIDE o CUBE_PROGRAMMER_BIN." >&2; exit 1; }

$(OBJECTS): | check-toolchain

$(BUILD)/%.o: %.c Makefile
	@mkdir -p "$(@D)"
	"$(CC)" $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

$(BUILD)/%.o: %.s Makefile
	@mkdir -p "$(@D)"
	"$(CC)" $(CPPFLAGS) $(ASFLAGS) -c "$<" -o "$@"

$(TARGET).elf: $(OBJECTS) $(LINKER_SCRIPT) Makefile | check-toolchain
	"$(CC)" $(OBJECTS) $(LDFLAGS) $(LDLIBS) -o "$@"
	"$(SIZE)" "$@"

$(TARGET).bin: $(TARGET).elf | check-toolchain
	"$(OBJCOPY)" -O binary "$<" "$@"

$(TARGET).hex: $(TARGET).elf | check-toolchain
	"$(OBJCOPY)" -O ihex "$<" "$@"

probe: check-programmer
	"$(PROGRAMMER)" -l st-link

connect: check-programmer
	$(WBA_PROGRAMMER) connect

flash: all check-programmer
	$(WBA_PROGRAMMER) flash "$(TARGET).elf"

run: check-programmer
	$(WBA_PROGRAMMER) run

# Una sola vez: arrancar desde flash sin consultar PH3/BOOT0. Requiere NRST.
boot-flash: check-programmer
	"$(PROGRAMMER)" -c port=SWD freq=$(SWD_FREQ) mode=UR reset=HWrst $(if $(SERIAL),sn=$(SERIAL)) -ob nSWBOOT0=0 nBOOT0=1

size: $(TARGET).elf
	"$(SIZE)" "$<"

clean:
	rm -rf build-cli

help:
	@echo "make -j8      Compilar el firmware (ELF, BIN y HEX en build-cli/)"
	@echo "make probe    Detectar ST-LINK por USB"
	@echo "make connect  Comprobar conexion SWD con el STM32"
	@echo "make flash    Compilar, cargar, verificar y reiniciar"
	@echo "make run      Reiniciar el STM32"
	@echo "make boot-flash  Configurar arranque desde flash; PH3 queda disponible para el sensor (una vez)"
	@echo "make size     Ver uso de flash y RAM"
	@echo "make clean    Borrar solamente build-cli/"
	@echo "Por defecto: NRST conectado, CONNECT_MODE=UR RESET=HWrst SWD_FREQ=100"
	@echo "Opciones: SWD_FREQ=1000 | SERIAL=numero_del_STLINK"
	@echo "Requiere python3 y las herramientas ya instaladas con CubeIDE."

-include $(DEPS)
