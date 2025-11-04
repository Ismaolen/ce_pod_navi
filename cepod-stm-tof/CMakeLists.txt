#THIS FILE IS AUTO GENERATED FROM THE TEMPLATE! DO NOT CHANGE!
set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_VERSION 1)
cmake_minimum_required(VERSION 4.0)

# specify cross-compilers and tools
set(CMAKE_C_COMPILER arm-none-eabi-gcc)
set(CMAKE_CXX_COMPILER arm-none-eabi-g++)
set(CMAKE_ASM_COMPILER  arm-none-eabi-gcc)
set(CMAKE_AR arm-none-eabi-ar)
set(CMAKE_OBJCOPY arm-none-eabi-objcopy)
set(CMAKE_OBJDUMP arm-none-eabi-objdump)
set(SIZE arm-none-eabi-size)
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# project settings
project(cepod-stm-tof C CXX ASM)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD 11)

#Uncomment for hardware floating point
#add_compile_definitions(ARM_MATH_CM4;ARM_MATH_MATRIX_CHECK;ARM_MATH_ROUNDING)
#add_compile_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)
#add_link_options(-mfloat-abi=hard -mfpu=fpv4-sp-d16)

#Uncomment for software floating point
#add_compile_options(-mfloat-abi=soft)

add_compile_options(-mcpu=cortex-m4 -mthumb -mthumb-interwork)
add_compile_options(-ffunction-sections -fdata-sections -fno-common -fmessage-length=0)

# uncomment to mitigate c++17 absolute addresses warnings
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wno-register")

# Enable assembler files preprocessing
add_compile_options($<$<COMPILE_LANGUAGE:ASM>:-x$<SEMICOLON>assembler-with-cpp>)

if ("${CMAKE_BUILD_TYPE}" STREQUAL "Release")
    message(STATUS "Maximum optimization for speed")
    add_compile_options(-Ofast)
elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "RelWithDebInfo")
    message(STATUS "Maximum optimization for speed, debug info included")
    add_compile_options(-Ofast -g)
elseif ("${CMAKE_BUILD_TYPE}" STREQUAL "MinSizeRel")
    message(STATUS "Maximum optimization for size")
    add_compile_options(-Os)
else ()
    message(STATUS "Minimal optimization, debug info included")
    add_compile_options(-Og -g)
endif ()

include_directories(
        ${CMAKE_SOURCE_DIR}/Core/Inc
        ${CMAKE_SOURCE_DIR}/Core/app/Inc
        ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Include
        ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32G4xx/Include
        ${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Inc
        ${CMAKE_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Inc
        ${CMAKE_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Inc
        ${CMAKE_SOURCE_DIR}/USB_Device/App
        ${CMAKE_SOURCE_DIR}/USB_Device/Target
        ${CMAKE_SOURCE_DIR}/Core/Inc/Vl53lcx_driver
)

add_definitions(
        -DUSE_HAL_DRIVER
        -DSTM32G474xx
)

file(GLOB_RECURSE SOURCES
        ${CMAKE_SOURCE_DIR}/Core/Src/*.c
        ${CMAKE_SOURCE_DIR}/Core/app/Src/*.c
        ${CMAKE_SOURCE_DIR}/Drivers/STM32G4xx_HAL_Driver/Src/*.c
        ${CMAKE_SOURCE_DIR}/Drivers/CMSIS/Device/ST/STM32G4xx/Source/Templates/*.c
        ${CMAKE_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Core/Src/*.c
        ${CMAKE_SOURCE_DIR}/Middlewares/ST/STM32_USB_Device_Library/Class/CDC/Src/*.c
        ${CMAKE_SOURCE_DIR}/USB_Device/App/*.c
        ${CMAKE_SOURCE_DIR}/USB_Device/Target/*.c
        ${CMAKE_SOURCE_DIR}/Core/Src/Vl53l5cx_driver/*.c
        ${CMAKE_SOURCE_DIR}/Core/Startup/*.s
)

set(LINKER_SCRIPT ${CMAKE_SOURCE_DIR}/STM32G474CEUX_FLASH.ld)

add_link_options(-Wl,-gc-sections,--print-memory-usage,-Map=${PROJECT_BINARY_DIR}/${PROJECT_NAME}.map)
add_link_options(-mcpu=cortex-m4 -mthumb -mthumb-interwork)
add_link_options(-T ${LINKER_SCRIPT})

add_executable(${PROJECT_NAME}.elf ${SOURCES})

set(HEX_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.hex)
set(BIN_FILE ${PROJECT_BINARY_DIR}/${PROJECT_NAME}.bin)

add_custom_command(TARGET ${PROJECT_NAME}.elf POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -Oihex $<TARGET_FILE:${PROJECT_NAME}.elf> ${HEX_FILE}
        COMMAND ${CMAKE_OBJCOPY} -Obinary $<TARGET_FILE:${PROJECT_NAME}.elf> ${BIN_FILE}
        COMMENT "Building ${HEX_FILE}
Building ${BIN_FILE}")







# Path to STM32_Programmer_CLI can be overridden from CMake cache or CLion settings
set(STM32_PROGRAMMER_CLI "/opt/stmcubeprogrammer/bin/STM32_Programmer_CLI" CACHE FILEPATH "Path to STM32_Programmer_CLI")

# Path to GNU Tools for STM32 bin directory (so arm-none-eabi-* are on PATH)
# Adjustable from CMake cache or CLion settings to match your installation
set(STM32_GNU_TOOLS_BIN
        "/opt/st/stm32cubeide_1.19.0/plugins/com.st.stm32cube.ide.mcu.externaltools.gnu-tools-for-stm32.13.3.rel1.linux64_1.0.0.202410170706/tools/bin"
        CACHE PATH "Path to GNU Tools for STM32 bin directory"
)

# Base PATH to use for the stm target to avoid problematic entries (e.g., Windows/WSL paths with spaces/parentheses)
# You can override this from the CMake cache if needed.
set(STM32_BASE_PATH "/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin" CACHE STRING "Base PATH used by stm target (appended after STM32_GNU_TOOLS_BIN)")


# Custom target to clean, build and then flash the generated .bin to the MCU using the CMake build
add_custom_target(flash
        COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target clean
        COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR} --target ${PROJECT_NAME}.elf
        COMMAND ${STM32_PROGRAMMER_CLI} --connect port=USB1 --download ${BIN_FILE} 0x08000000 -v --start
        COMMENT "Clean, build and flash ${PROJECT_NAME} (.bin) to STM32 at 0x08000000"
        USES_TERMINAL
)

# Custom target 'stm': build via STM32CubeIDE-generated makefile, then flash.
# It ensures the GNU Tools for STM32 are available on PATH, performs a clean, builds,
# converts the resulting ELF to the CMake binary (.bin) path, and flashes it.
add_custom_target(stm
        COMMAND ${CMAKE_COMMAND} -E env "PATH=${STM32_GNU_TOOLS_BIN}:${STM32_BASE_PATH}" make -C ${CMAKE_SOURCE_DIR}/Debug -f makefile clean -j 20
        COMMAND ${CMAKE_COMMAND} -E env "PATH=${STM32_GNU_TOOLS_BIN}:${STM32_BASE_PATH}" make -C ${CMAKE_SOURCE_DIR}/Debug -f makefile all -j 20
        # Ensure output dir exists and convert ELF from Debug/ to the expected CMake BIN_FILE path
        COMMAND ${CMAKE_COMMAND} -E make_directory ${PROJECT_BINARY_DIR}
        COMMAND ${CMAKE_COMMAND} -E env "PATH=${STM32_GNU_TOOLS_BIN}:${STM32_BASE_PATH}" ${CMAKE_OBJCOPY} -Obinary ${CMAKE_SOURCE_DIR}/Debug/${PROJECT_NAME}.elf ${BIN_FILE}
        COMMAND ${STM32_PROGRAMMER_CLI} --connect port=USB1 --download ${BIN_FILE} 0x08000000 -v --start
        COMMENT "Build via Debug/makefile and flash ${PROJECT_NAME} (.bin) to STM32 at 0x08000000"
        USES_TERMINAL
)


