################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Inc/rotation/Src/rotate_in_place.c \
../Core/Inc/rotation/Src/usb_ring.c 

C_DEPS += \
./Core/Inc/rotation/Src/rotate_in_place.d \
./Core/Inc/rotation/Src/usb_ring.d 

OBJS += \
./Core/Inc/rotation/Src/rotate_in_place.o \
./Core/Inc/rotation/Src/usb_ring.o 


# Each subdirectory must supply rules for building sources it contributes
Core/Inc/rotation/Src/%.o Core/Inc/rotation/Src/%.su Core/Inc/rotation/Src/%.cyclo: ../Core/Inc/rotation/Src/%.c Core/Inc/rotation/Src/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu17 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G431xx -c -I../Core/Inc -I../USB_Device/App -I../USB_Device/Target -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Inc-2f-rotation-2f-Src

clean-Core-2f-Inc-2f-rotation-2f-Src:
	-$(RM) ./Core/Inc/rotation/Src/rotate_in_place.cyclo ./Core/Inc/rotation/Src/rotate_in_place.d ./Core/Inc/rotation/Src/rotate_in_place.o ./Core/Inc/rotation/Src/rotate_in_place.su ./Core/Inc/rotation/Src/usb_ring.cyclo ./Core/Inc/rotation/Src/usb_ring.d ./Core/Inc/rotation/Src/usb_ring.o ./Core/Inc/rotation/Src/usb_ring.su

.PHONY: clean-Core-2f-Inc-2f-rotation-2f-Src

