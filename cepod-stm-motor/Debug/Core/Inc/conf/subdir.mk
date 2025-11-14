################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Inc/conf/config.c 

C_DEPS += \
./Core/Inc/conf/config.d 

OBJS += \
./Core/Inc/conf/config.o 


# Each subdirectory must supply rules for building sources it contributes
Core/Inc/conf/%.o Core/Inc/conf/%.su Core/Inc/conf/%.cyclo: ../Core/Inc/conf/%.c Core/Inc/conf/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu17 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx -c -I../Core/Inc -I../USB_Device/App -I../USB_Device/Target -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Inc-2f-conf

clean-Core-2f-Inc-2f-conf:
	-$(RM) ./Core/Inc/conf/config.cyclo ./Core/Inc/conf/config.d ./Core/Inc/conf/config.o ./Core/Inc/conf/config.su

.PHONY: clean-Core-2f-Inc-2f-conf

