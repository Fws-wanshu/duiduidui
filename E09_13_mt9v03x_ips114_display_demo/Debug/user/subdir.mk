################################################################################
# Automatically-generated file. Do not edit!
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../user/car_image.c \
../user/car_motor.c \
../user/cpu0_main.c \
../user/cpu1_main.c \
../user/isr.c \
../user/small_driver_uart_control.c 

COMPILED_SRCS += \
user/car_image.src \
user/car_motor.src \
user/cpu0_main.src \
user/cpu1_main.src \
user/isr.src \
user/small_driver_uart_control.src 

C_DEPS += \
user/car_image.d \
user/car_motor.d \
user/cpu0_main.d \
user/cpu1_main.d \
user/isr.d \
user/small_driver_uart_control.d 

OBJS += \
user/car_image.o \
user/car_motor.o \
user/cpu0_main.o \
user/cpu1_main.o \
user/isr.o \
user/small_driver_uart_control.o 


# Each subdirectory must supply rules for building sources it contributes
user/car_image.src: ../user/car_image.c user/subdir.mk
	cctc -cs --dep-file="$(*F).d" --misrac-version=2004 -D__CPU__=tc26xb "-fC:/Users/xiong/AURIX-v1.10.2-workspace/E09_13_mt9v03x_ips114_display_demo/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
user/car_image.o: user/car_image.src user/subdir.mk
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
user/car_motor.src: ../user/car_motor.c user/subdir.mk
	cctc -cs --dep-file="$(*F).d" --misrac-version=2004 -D__CPU__=tc26xb "-fC:/Users/xiong/AURIX-v1.10.2-workspace/E09_13_mt9v03x_ips114_display_demo/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
user/car_motor.o: user/car_motor.src user/subdir.mk
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
user/cpu0_main.src: ../user/cpu0_main.c user/subdir.mk
	cctc -cs --dep-file="$(*F).d" --misrac-version=2004 -D__CPU__=tc26xb "-fC:/Users/xiong/AURIX-v1.10.2-workspace/E09_13_mt9v03x_ips114_display_demo/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
user/cpu0_main.o: user/cpu0_main.src user/subdir.mk
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
user/cpu1_main.src: ../user/cpu1_main.c user/subdir.mk
	cctc -cs --dep-file="$(*F).d" --misrac-version=2004 -D__CPU__=tc26xb "-fC:/Users/xiong/AURIX-v1.10.2-workspace/E09_13_mt9v03x_ips114_display_demo/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
user/cpu1_main.o: user/cpu1_main.src user/subdir.mk
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
user/isr.src: ../user/isr.c user/subdir.mk
	cctc -cs --dep-file="$(*F).d" --misrac-version=2004 -D__CPU__=tc26xb "-fC:/Users/xiong/AURIX-v1.10.2-workspace/E09_13_mt9v03x_ips114_display_demo/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
user/isr.o: user/isr.src user/subdir.mk
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"
user/small_driver_uart_control.src: ../user/small_driver_uart_control.c user/subdir.mk
	cctc -cs --dep-file="$(*F).d" --misrac-version=2004 -D__CPU__=tc26xb "-fC:/Users/xiong/AURIX-v1.10.2-workspace/E09_13_mt9v03x_ips114_display_demo/Debug/TASKING_C_C___Compiler-Include_paths__-I_.opt" --iso=99 --c++14 --language=+volatile --exceptions --anachronisms --fp-model=3 -O0 --tradeoff=4 --compact-max-size=200 -g -Wc-w544 -Wc-w557 -Ctc26xb -Y0 -N0 -Z0 -o "$@" "$<"
user/small_driver_uart_control.o: user/small_driver_uart_control.src user/subdir.mk
	astc -Og -Os --no-warnings= --error-limit=42 -o  "$@" "$<"

clean: clean-user

clean-user:
	-$(RM) user/car_image.d user/car_image.o user/car_image.src user/car_motor.d user/car_motor.o user/car_motor.src user/cpu0_main.d user/cpu0_main.o user/cpu0_main.src user/cpu1_main.d user/cpu1_main.o user/cpu1_main.src user/isr.d user/isr.o user/isr.src user/small_driver_uart_control.d user/small_driver_uart_control.o user/small_driver_uart_control.src

.PHONY: clean-user

