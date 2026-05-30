################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Home_control/Home_control.c 

OBJS += \
./Home_control/Home_control.o 

C_DEPS += \
./Home_control/Home_control.d 


# Each subdirectory must supply rules for building sources it contributes
Home_control/%.o Home_control/%.su Home_control/%.cyclo: ../Home_control/%.c Home_control/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xE -c -I../Core/Inc -I"C:/DK/2. Code/STM_Code/ARM4_DOF/LIB/LCD" -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/STM32F1xx_HAL_Driver/Inc -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/CMSIS/Device/ST/STM32F1xx/Include -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/CMSIS/Include -I"C:/DK/2. Code/STM_Code/ARM4_DOF/Motion" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Home_control

clean-Home_control:
	-$(RM) ./Home_control/Home_control.cyclo ./Home_control/Home_control.d ./Home_control/Home_control.o ./Home_control/Home_control.su

.PHONY: clean-Home_control

