################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Motion/Homing.c \
../Motion/Motion.c \
../Motion/RobotIK.c \
../Motion/Trajectory.c \
../Motion/Uart_cmd.c \
../Motion/ik_move.c \
../Motion/tomato_api.c \
../Motion/visual_servo.c 

OBJS += \
./Motion/Homing.o \
./Motion/Motion.o \
./Motion/RobotIK.o \
./Motion/Trajectory.o \
./Motion/Uart_cmd.o \
./Motion/ik_move.o \
./Motion/tomato_api.o \
./Motion/visual_servo.o 

C_DEPS += \
./Motion/Homing.d \
./Motion/Motion.d \
./Motion/RobotIK.d \
./Motion/Trajectory.d \
./Motion/Uart_cmd.d \
./Motion/ik_move.d \
./Motion/tomato_api.d \
./Motion/visual_servo.d 


# Each subdirectory must supply rules for building sources it contributes
Motion/%.o Motion/%.su Motion/%.cyclo: ../Motion/%.c Motion/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xE -c -I../Core/Inc -I"C:/DK/2. Code/STM_Code/ARM4_DOF/LIB/LCD" -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/STM32F1xx_HAL_Driver/Inc -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/CMSIS/Device/ST/STM32F1xx/Include -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/CMSIS/Include -I"C:/DK/2. Code/STM_Code/ARM4_DOF/Motion" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Motion

clean-Motion:
	-$(RM) ./Motion/Homing.cyclo ./Motion/Homing.d ./Motion/Homing.o ./Motion/Homing.su ./Motion/Motion.cyclo ./Motion/Motion.d ./Motion/Motion.o ./Motion/Motion.su ./Motion/RobotIK.cyclo ./Motion/RobotIK.d ./Motion/RobotIK.o ./Motion/RobotIK.su ./Motion/Trajectory.cyclo ./Motion/Trajectory.d ./Motion/Trajectory.o ./Motion/Trajectory.su ./Motion/Uart_cmd.cyclo ./Motion/Uart_cmd.d ./Motion/Uart_cmd.o ./Motion/Uart_cmd.su ./Motion/ik_move.cyclo ./Motion/ik_move.d ./Motion/ik_move.o ./Motion/ik_move.su ./Motion/tomato_api.cyclo ./Motion/tomato_api.d ./Motion/tomato_api.o ./Motion/tomato_api.su ./Motion/visual_servo.cyclo ./Motion/visual_servo.d ./Motion/visual_servo.o ./Motion/visual_servo.su

.PHONY: clean-Motion

