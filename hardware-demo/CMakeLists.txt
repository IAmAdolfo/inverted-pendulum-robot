cmake_minimum_required(VERSION 3.22)
project(encoder_demo C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(BASE ${CMAKE_CURRENT_LIST_DIR}/../Microcontroller/encoder_test)
set(CONTROL ${CMAKE_CURRENT_LIST_DIR}/../shared)
set(HAL ${BASE}/Drivers/STM32G4xx_HAL_Driver)
set(BSP ${BASE}/Drivers/BSP/STM32G4xx_Nucleo)
set(MCU -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)
add_executable(encoder_demo.elf firmware/main.c firmware/demo_board.c firmware/demo_core.c
    ${CONTROL}/rover_control.c ${CONTROL}/rover_encoder.c ${CONTROL}/rover_odometry.c ${CONTROL}/rover_motor.c ${CONTROL}/rover_trajectory.c ${CONTROL}/rover_time_warp.c ${CONTROL}/rover_yaw.c ${CONTROL}/rover_dynamics.c ${BASE}/startup_stm32g431xx.s
    ${BASE}/Core/Src/stm32g4xx_it.c ${BASE}/Core/Src/stm32g4xx_hal_msp.c
    ${BASE}/Core/Src/sysmem.c ${BASE}/Core/Src/syscalls.c ${BASE}/Core/Src/system_stm32g4xx.c
    ${BSP}/stm32g4xx_nucleo.c)
foreach(MODULE hal hal_rcc hal_rcc_ex hal_flash hal_flash_ex hal_flash_ramfunc
        hal_gpio hal_exti hal_dma hal_dma_ex hal_pwr hal_pwr_ex hal_cortex
        hal_tim hal_tim_ex hal_uart hal_uart_ex)
    target_sources(encoder_demo.elf PRIVATE ${HAL}/Src/stm32g4xx_${MODULE}.c)
endforeach()
target_include_directories(encoder_demo.elf PRIVATE firmware ${CONTROL} ${BASE}/Core/Inc
    ${HAL}/Inc ${HAL}/Inc/Legacy ${BSP} ${BASE}/Drivers/CMSIS/Include
    ${BASE}/Drivers/CMSIS/Device/ST/STM32G4xx/Include)
target_compile_definitions(encoder_demo.elf PRIVATE USE_NUCLEO_64 USE_HAL_DRIVER STM32G431xx)
option(DEMO_CONTROLLER_TEST "Enable board controller modes after bench verification" OFF)
option(DEMO_SCOPE_TEST "Enable bounded jog pulses only; motor supply must be disconnected" OFF)
if(DEMO_SCOPE_TEST AND DEMO_CONTROLLER_TEST)
    message(FATAL_ERROR "Select scope or controller test, not both")
endif()
if(DEMO_CONTROLLER_TEST)
    target_compile_definitions(encoder_demo.elf PRIVATE DEMO_MOTOR_ALLOWED=1)
endif()
set(DEMO_SCOPE_SIDE 0 CACHE STRING "Scope motor: 0 left, 1 right, 2 selectable")
if(DEMO_SCOPE_TEST)
    if(NOT DEMO_SCOPE_SIDE MATCHES "^[012]$")
        message(FATAL_ERROR "DEMO_SCOPE_SIDE must be 0, 1 or 2")
    endif()
    target_compile_definitions(encoder_demo.elf PRIVATE DEMO_SCOPE_TEST=1 DEMO_MOTOR_ALLOWED=1 DEMO_SCOPE_SIDE=${DEMO_SCOPE_SIDE})
endif()
target_compile_options(encoder_demo.elf PRIVATE ${MCU} -O2 -g3 -Wall -Wextra -ffunction-sections -fdata-sections)
target_link_options(encoder_demo.elf PRIVATE ${MCU} --specs=nano.specs --specs=nosys.specs
    -T${BASE}/STM32G431xx_FLASH.ld -Wl,--gc-sections -Wl,-Map=encoder_demo.map -Wl,--print-memory-usage)
target_link_libraries(encoder_demo.elf PRIVATE m)
add_custom_command(TARGET encoder_demo.elf POST_BUILD
    COMMAND arm-none-eabi-objcopy -O binary $<TARGET_FILE:encoder_demo.elf> encoder_demo.bin)
