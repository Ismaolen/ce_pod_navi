################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/app/Src/debug_helper.c \
../Core/app/Src/sensor_min.c \
../Core/app/Src/usb_ring.c 

C_DEPS += \
./Core/app/Src/debug_helper.d \
./Core/app/Src/sensor_min.d \
./Core/app/Src/usb_ring.d 

OBJS += \
./Core/app/Src/debug_helper.o \
./Core/app/Src/sensor_min.o \
./Core/app/Src/usb_ring.o 


# Each subdirectory must supply rules for building sources it contributes
Core/app/Src/%.o Core/app/Src/%.su Core/app/Src/%.cyclo: ../Core/app/Src/%.c Core/app/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu17 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I../USB_Device/App -I../USB_Device/Target -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -O3 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-app-2f-Src

clean-Core-2f-app-2f-Src:
	-$(RM) ./Core/app/Src/debug_helper.cyclo ./Core/app/Src/debug_helper.d ./Core/app/Src/debug_helper.o ./Core/app/Src/debug_helper.su ./Core/app/Src/sensor_min.cyclo ./Core/app/Src/sensor_min.d ./Core/app/Src/sensor_min.o ./Core/app/Src/sensor_min.su ./Core/app/Src/usb_ring.cyclo ./Core/app/Src/usb_ring.d ./Core/app/Src/usb_ring.o ./Core/app/Src/usb_ring.su

.PHONY: clean-Core-2f-app-2f-Src

