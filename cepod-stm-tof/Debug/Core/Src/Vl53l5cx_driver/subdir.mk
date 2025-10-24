################################################################################
# Automatically-generated file. Do not edit!
# Toolchain: GNU Tools for STM32 (13.3.rel1)
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
../Core/Src/Vl53l5cx_driver/vl53l5cx_api.c \
../Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_detection_thresholds.c \
../Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_motion_indicator.c \
../Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_xtalk.c 

C_DEPS += \
./Core/Src/Vl53l5cx_driver/vl53l5cx_api.d \
./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_detection_thresholds.d \
./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_motion_indicator.d \
./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_xtalk.d 

OBJS += \
./Core/Src/Vl53l5cx_driver/vl53l5cx_api.o \
./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_detection_thresholds.o \
./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_motion_indicator.o \
./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_xtalk.o 


# Each subdirectory must supply rules for building sources it contributes
Core/Src/Vl53l5cx_driver/%.o Core/Src/Vl53l5cx_driver/%.su Core/Src/Vl53l5cx_driver/%.cyclo: ../Core/Src/Vl53l5cx_driver/%.c Core/Src/Vl53l5cx_driver/subdir.mk
	arm-none-eabi-gcc "$<" -mcpu=cortex-m4 -std=gnu11 -g3 -DDEBUG -DUSE_HAL_DRIVER -DSTM32G474xx -c -I../Core/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc -I../Drivers/STM32G4xx_HAL_Driver/Inc/Legacy -I../Drivers/CMSIS/Device/ST/STM32G4xx/Include -I../Drivers/CMSIS/Include -I../USB_Device/App -I../USB_Device/Target -I../Middlewares/ST/STM32_USB_Device_Library/Core/Inc -I../Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc -O0 -ffunction-sections -fdata-sections -Wall -fstack-usage -fcyclomatic-complexity -MMD -MP -MF"$(@:%.o=%.d)" -MT"$@" --specs=nano.specs -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb -o "$@"

clean: clean-Core-2f-Src-2f-Vl53l5cx_driver

clean-Core-2f-Src-2f-Vl53l5cx_driver:
	-$(RM) ./Core/Src/Vl53l5cx_driver/vl53l5cx_api.cyclo ./Core/Src/Vl53l5cx_driver/vl53l5cx_api.d ./Core/Src/Vl53l5cx_driver/vl53l5cx_api.o ./Core/Src/Vl53l5cx_driver/vl53l5cx_api.su ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_detection_thresholds.cyclo ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_detection_thresholds.d ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_detection_thresholds.o ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_detection_thresholds.su ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_motion_indicator.cyclo ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_motion_indicator.d ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_motion_indicator.o ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_motion_indicator.su ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_xtalk.cyclo ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_xtalk.d ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_xtalk.o ./Core/Src/Vl53l5cx_driver/vl53l5cx_plugin_xtalk.su

.PHONY: clean-Core-2f-Src-2f-Vl53l5cx_driver

