################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (12.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Motion_DK/Motion_DK.c \
../Motion_DK/inverse_kinematics.c 

OBJS += \
./Motion_DK/Motion_DK.o \
./Motion_DK/inverse_kinematics.o 

C_DEPS += \
./Motion_DK/Motion_DK.d \
./Motion_DK/inverse_kinematics.d 


# Each subdirectory must supply rules for building sources it contributes
Motion_DK/%.o Motion_DK/%.su Motion_DK/%.cyclo: ../Motion_DK/%.c Motion_DK/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m3 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32F103xE -c -I../Core/Inc -I"C:/DK/2. Code/STM_Code/ARM4_DOF/LIB/LCD" -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/STM32F1xx_HAL_Driver/Inc -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/STM32F1xx_HAL_Driver/Inc/Legacy -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/CMSIS/Device/ST/STM32F1xx/Include -IC:/Users/hungdk4/STM32Cube/Repository/STM32Cube_FW_F1_V1.8.7/Drivers/CMSIS/Include -I"C:/DK/2. Code/STM_Code/ARM4_DOF/Motion" -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfloat-abi=soft -mthumb -o "$@"

clean: clean-Motion_DK

clean-Motion_DK:
	-$(RM) ./Motion_DK/Motion_DK.cyclo ./Motion_DK/Motion_DK.d ./Motion_DK/Motion_DK.o ./Motion_DK/Motion_DK.su ./Motion_DK/inverse_kinematics.cyclo ./Motion_DK/inverse_kinematics.d ./Motion_DK/inverse_kinematics.o ./Motion_DK/inverse_kinematics.su

.PHONY: clean-Motion_DK

