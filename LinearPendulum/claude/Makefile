# Firmware péndulo invertido lineal — NUCLEO-F446RE + X-NUCLEO-IHM04A1
TARGET  = pendulum
BUILD   = build
PREFIX  = arm-none-eabi-
CC      = $(PREFIX)gcc
AS      = $(PREFIX)gcc -x assembler-with-cpp
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size

HAL = Drivers/STM32F4xx_HAL_Driver/Src
C_SOURCES = $(wildcard Core/Src/*.c) \
  Drivers/CMSIS_Device_F4/Source/system_stm32f4xx.c \
  $(HAL)/stm32f4xx_hal.c $(HAL)/stm32f4xx_hal_cortex.c $(HAL)/stm32f4xx_hal_rcc.c \
  $(HAL)/stm32f4xx_hal_rcc_ex.c $(HAL)/stm32f4xx_hal_gpio.c $(HAL)/stm32f4xx_hal_dma.c \
  $(HAL)/stm32f4xx_hal_pwr.c $(HAL)/stm32f4xx_hal_pwr_ex.c $(HAL)/stm32f4xx_hal_flash.c \
  $(HAL)/stm32f4xx_hal_flash_ex.c $(HAL)/stm32f4xx_hal_tim.c $(HAL)/stm32f4xx_hal_tim_ex.c \
  $(HAL)/stm32f4xx_hal_uart.c $(HAL)/stm32f4xx_hal_exti.c
ASM_SOURCES = Drivers/CMSIS_Device_F4/Source/startup_stm32f446xx.s

MCU    = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS   = -DUSE_HAL_DRIVER -DSTM32F446xx
INCS   = -ICore/Inc -IDrivers/STM32F4xx_HAL_Driver/Inc -IDrivers/CMSIS_Device_F4/Include -IDrivers/CMSIS_Include
CFLAGS = $(MCU) $(DEFS) $(INCS) -O2 -g3 -Wall -Wextra -Wno-unused-parameter -fdata-sections -ffunction-sections -MMD -MP
LDFLAGS = $(MCU) -specs=nano.specs -u _printf_float -u _scanf_float -TSTM32F446RETx_FLASH.ld \
  -Wl,-Map=$(BUILD)/$(TARGET).map,--cref -Wl,--gc-sections -Wl,--no-warn-rwx-segments -lc -lm

OBJECTS  = $(addprefix $(BUILD)/,$(notdir $(C_SOURCES:.c=.o)))
OBJECTS += $(addprefix $(BUILD)/,$(notdir $(ASM_SOURCES:.s=.o)))
vpath %.c $(sort $(dir $(C_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

all: $(BUILD)/$(TARGET).elf $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: %.c Makefile | $(BUILD)
	$(CC) -c $(CFLAGS) $< -o $@
$(BUILD)/%.o: %.s Makefile | $(BUILD)
	$(AS) -c $(MCU) $< -o $@
$(BUILD)/$(TARGET).elf: $(OBJECTS)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SIZE) $@
$(BUILD)/%.bin: $(BUILD)/%.elf
	$(OBJCOPY) -O binary -S $< $@
$(BUILD):
	mkdir -p $@

flash: all
	openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "program $(BUILD)/$(TARGET).elf verify reset exit"

clean:
	rm -rf $(BUILD)

.PHONY: all flash clean
-include $(wildcard $(BUILD)/*.d)
