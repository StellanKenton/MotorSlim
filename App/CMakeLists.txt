cmake_minimum_required(VERSION 3.22)

project(app C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# ---------------------------------------------------------------------------
# Target MCU
# ---------------------------------------------------------------------------
set(APP_JLINK_DEVICE STM32G431CB)
set(APP_JLINK_SPEED 4000)
set(APP_LINKER_SCRIPT ${CMAKE_SOURCE_DIR}/stm32g431cb.ld)

set(APP_MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

set(APP_DEFINES
    STM32G431xx
    USE_FULL_LL_DRIVER
    HSE_VALUE=24000000U
)

# ---------------------------------------------------------------------------
# Vendor code (Firmware/, kept unmodified)
# ---------------------------------------------------------------------------
set(FW_DIR ${CMAKE_SOURCE_DIR}/Firmware)

set(FW_INCLUDES
    ${FW_DIR}/CMSIS/Include
    ${FW_DIR}/CMSIS/Device/ST/STM32G4xx/Include
    ${FW_DIR}/STM32G4xx_HAL_Driver/Inc
    ${FW_DIR}/SEGGER_RTT/RTT
    ${FW_DIR}/SEGGER_RTT/Config
)

set(FW_SOURCES
    ${FW_DIR}/CMSIS/Device/ST/STM32G4xx/Source/Templates/gcc/startup_stm32g431xx.s
    ${FW_DIR}/CMSIS/Device/ST/STM32G4xx/Source/Templates/system_stm32g4xx.c
    ${FW_DIR}/SEGGER_RTT/RTT/SEGGER_RTT.c
    ${FW_DIR}/SEGGER_RTT/RTT/SEGGER_RTT_ASM_ARMv7M.S
)

# ---------------------------------------------------------------------------
# Project code (User/)
# ---------------------------------------------------------------------------
set(USER_DIR ${CMAKE_SOURCE_DIR}/User)

set(USER_INCLUDES
    ${USER_DIR}/app
    ${USER_DIR}/bsp
    ${USER_DIR}/module/log
)

set(USER_SOURCES
    ${USER_DIR}/app/main.c
    ${USER_DIR}/app/taskmanager.c
    ${USER_DIR}/bsp/bspclock.c
    ${USER_DIR}/bsp/bsptick.c
    ${USER_DIR}/module/log/log.c
    ${USER_DIR}/module/log/logfmt.c
    ${USER_DIR}/module/log/portlog.c
)

# ---------------------------------------------------------------------------
# Firmware image
# ---------------------------------------------------------------------------
add_executable(${PROJECT_NAME} ${FW_SOURCES} ${USER_SOURCES})

target_include_directories(${PROJECT_NAME} PRIVATE ${USER_INCLUDES} ${FW_INCLUDES})
target_compile_definitions(${PROJECT_NAME} PRIVATE ${APP_DEFINES})

target_compile_options(${PROJECT_NAME} PRIVATE
    ${APP_MCU_FLAGS}
    -Wall
    -Wextra
    -Wdouble-promotion
    -ffunction-sections
    -fdata-sections
    -fstack-usage
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g>
    $<$<COMPILE_LANGUAGE:ASM>:-x assembler-with-cpp>
)

target_link_options(${PROJECT_NAME} PRIVATE
    ${APP_MCU_FLAGS}
    -T${APP_LINKER_SCRIPT}
    --specs=nano.specs
    -Wl,--gc-sections
    -Wl,--print-memory-usage
    -Wl,-Map=${CMAKE_BINARY_DIR}/${PROJECT_NAME}.map,--cref
)

set_target_properties(${PROJECT_NAME} PROPERTIES LINK_DEPENDS ${APP_LINKER_SCRIPT})

add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.hex
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${PROJECT_NAME}> ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.bin
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${PROJECT_NAME}>
)

# ---------------------------------------------------------------------------
# J-Link: flash and RTT
# ---------------------------------------------------------------------------
set(APP_JLINK_ARGS -device ${APP_JLINK_DEVICE} -if SWD -speed ${APP_JLINK_SPEED})

file(WRITE ${CMAKE_BINARY_DIR}/flash.jlink
    "r\nh\nloadfile ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.hex\nr\ng\nexit\n")

add_custom_target(flash
    COMMAND JLinkExe ${APP_JLINK_ARGS} -autoconnect 1 -NoGui 1 -ExitOnError 1
            -CommandFile ${CMAKE_BINARY_DIR}/flash.jlink
    DEPENDS ${PROJECT_NAME}
    USES_TERMINAL
)

add_custom_target(rtt
    COMMAND JLinkRTTLogger -Device ${APP_JLINK_DEVICE} -If SWD -Speed ${APP_JLINK_SPEED}
            -RTTChannel 0 /dev/stdout
    USES_TERMINAL
)
