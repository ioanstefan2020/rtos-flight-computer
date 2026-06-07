# Makefile for stm32 flight computer
TARGET = flight_computer
PREFIX = arm-none-eabi-
CC = $(PREFIX)gcc
CP = $(PREFIX)objcopy
SZ = $(PREFIX)size

CPU = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS = $(CPU) -ICore/Inc -O2 -Wall

SRCS = Core/Src/main.c \
       Core/Src/imu_driver.c \
       Core/Src/kalman_filter.c \
       Core/Src/pid_controller.c

OBJS = $(SRCS:.c=.o)

all: $(TARGET).bin

$(TARGET).bin: $(TARGET).elf
	$(CP) -O binary $< $@
	$(SZ) $<

$(TARGET).elf: $(OBJS)
	$(CC) $(OBJS) -specs=nano.specs -Wl,--gc-sections -o $@

%.o: %.c
	$(CC) -c $(CFLAGS) $< -o $@

# pc test simulator
sim:
	gcc -ICore/Inc -DMOCK_STM32 -O2 Core/Src/*.c -lpthread -lm -o flight_sim

clean:
	rm -f Core/Src/*.o *.elf *.bin flight_sim
