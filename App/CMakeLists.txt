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
# J-Link Remote Server reached through the SSH tunnel (same as Ozone and Upper);
# configure with -DAPP_JLINK_IP= for a probe on local USB
set(APP_JLINK_IP "127.0.0.1:19020" CACHE STRING "J-Link remote server host:port, empty = USB")
# RTT telnet port of the console target, away from the default 19021 other tools use
set(APP_JLINK_RTT_PORT 19031)
set(APP_LINKER_SCRIPT ${CMAKE_SOURCE_DIR}/stm32g431cb.ld)

set(APP_MCU_FLAGS -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard)

set(APP_DEFINES
    STM32G431xx
    USE_FULL_LL_DRIVER
    HSE_VALUE=24000000U
    # RTT down-buffer 0 carries console input; the SEGGER default of 16 byte is
    # shorter than one command line. Set here because Firmware/ stays unmodified.
    BUFFER_SIZE_DOWN=128
    # RTT up-buffer 0 carries the log and drops what does not fit. One "motor"
    # status after a trip takes up to about 1300 byte, more than the default 1024.
    BUFFER_SIZE_UP=1536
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
    ${USER_DIR}/app/alarm
    ${USER_DIR}/app/background
    ${USER_DIR}/app/comm
    ${USER_DIR}/app/motorlib
    ${USER_DIR}/app/safety
    ${USER_DIR}/app/sensor
    ${USER_DIR}/app/system
    ${USER_DIR}/bsp
    ${USER_DIR}/module/as5600
    ${USER_DIR}/module/console
    ${USER_DIR}/module/log
    ${USER_DIR}/module/scope
)

set(USER_SOURCES
    ${USER_DIR}/app/main.c
    ${USER_DIR}/app/taskmanager.c
    ${USER_DIR}/app/alarm/alarmtask.c
    ${USER_DIR}/app/background/backgroundtask.c
    ${USER_DIR}/app/comm/commtask.c
    ${USER_DIR}/app/motorlib/focdebug.c
    ${USER_DIR}/app/motorlib/focmath.c
    ${USER_DIR}/app/motorlib/focpi.c
    ${USER_DIR}/app/motorlib/focpos.c
    ${USER_DIR}/app/motorlib/focspeed.c
    ${USER_DIR}/app/motorlib/motoralign.c
    ${USER_DIR}/app/motorlib/motorangle.c
    ${USER_DIR}/app/motorlib/motorctrl.c
    ${USER_DIR}/app/motorlib/motordebug.c
    ${USER_DIR}/app/motorlib/motorfoc.c
    ${USER_DIR}/app/motorlib/motormode.c
    ${USER_DIR}/app/motorlib/motorprotect.c
    ${USER_DIR}/app/motorlib/motorreport.c
    ${USER_DIR}/app/motorlib/motorrequest.c
    ${USER_DIR}/app/motorlib/motorscope.c
    ${USER_DIR}/app/motorlib/motorservo.c
    ${USER_DIR}/app/motorlib/motorstats.c
    ${USER_DIR}/app/motorlib/motortiming.c
    ${USER_DIR}/app/safety/safetytask.c
    ${USER_DIR}/app/sensor/rotorspeed.c
    ${USER_DIR}/app/sensor/sensordebug.c
    ${USER_DIR}/app/sensor/sensortask.c
    ${USER_DIR}/app/system/systemtask.c
    ${USER_DIR}/app/system/sysdebug.c
    ${USER_DIR}/bsp/bspadc.c
    ${USER_DIR}/bsp/bspbutton.c
    ${USER_DIR}/bsp/bspccm.c
    ${USER_DIR}/bsp/bspclock.c
    ${USER_DIR}/bsp/bspcordic.c
    ${USER_DIR}/bsp/bspfasttick.c
    ${USER_DIR}/bsp/bspi2c.c
    ${USER_DIR}/bsp/bsppwm.c
    ${USER_DIR}/bsp/bsptick.c
    ${USER_DIR}/module/as5600/as5600.c
    ${USER_DIR}/module/console/console.c
    ${USER_DIR}/module/console/portconsole.c
    ${USER_DIR}/module/log/log.c
    ${USER_DIR}/module/log/logfmt.c
    ${USER_DIR}/module/log/portlog.c
    ${USER_DIR}/module/scope/portscope.c
    ${USER_DIR}/module/scope/scope.c
)

# ---------------------------------------------------------------------------
# Firmware image
# ---------------------------------------------------------------------------
add_executable(${PROJECT_NAME} ${FW_SOURCES} ${USER_SOURCES})

target_include_directories(${PROJECT_NAME} PRIVATE ${USER_INCLUDES} ${FW_INCLUDES})
target_compile_definitions(${PROJECT_NAME} PRIVATE ${APP_DEFINES})
# libm for sinf / cosf (motorlib/focmath.c)
target_link_libraries(${PROJECT_NAME} PRIVATE m)

target_compile_options(${PROJECT_NAME} PRIVATE
    ${APP_MCU_FLAGS}
    -Wall
    -Wextra
    -Wdouble-promotion
    -ffunction-sections
    -fdata-sections
    -fstack-usage
    -fno-math-errno     # sqrtf becomes one VSQRT, also with -Og; nothing reads errno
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
# J-Link: flash, reset, RTT log and RTT console
# ---------------------------------------------------------------------------
set(APP_JLINK_ARGS -device ${APP_JLINK_DEVICE} -if SWD -speed ${APP_JLINK_SPEED})
set(APP_JLINK_HOST_ARGS)
if(APP_JLINK_IP)
    set(APP_JLINK_HOST_ARGS -IP ${APP_JLINK_IP})
endif()
list(PREPEND APP_JLINK_ARGS ${APP_JLINK_HOST_ARGS})
list(JOIN APP_JLINK_ARGS " " APP_JLINK_ARGS_TEXT)

file(WRITE ${CMAKE_BINARY_DIR}/flash.jlink
    "r\nh\nloadfile ${CMAKE_BINARY_DIR}/${PROJECT_NAME}.hex\nr\ng\nexit\n")

add_custom_target(flash
    COMMAND JLinkExe ${APP_JLINK_ARGS} -autoconnect 1 -NoGui 1 -ExitOnError 1
            -CommandFile ${CMAKE_BINARY_DIR}/flash.jlink
    DEPENDS ${PROJECT_NAME}
    USES_TERMINAL
)

file(WRITE ${CMAKE_BINARY_DIR}/reset.jlink "r\ng\nexit\n")

add_custom_target(reset
    COMMAND JLinkExe ${APP_JLINK_ARGS} -autoconnect 1 -NoGui 1 -ExitOnError 1
            -CommandFile ${CMAKE_BINARY_DIR}/reset.jlink
    USES_TERMINAL
)

add_custom_target(rtt
    COMMAND JLinkRTTLogger ${APP_JLINK_HOST_ARGS} -Device ${APP_JLINK_DEVICE} -If SWD -Speed ${APP_JLINK_SPEED}
            -RTTChannel 0 /dev/stdout
    USES_TERMINAL
)

# Interactive RTT console: JLinkExe holds the connection (its RTT telnet server
# is on localhost:APP_JLINK_RTT_PORT) while JLinkRTTClient shows channel 0 and sends typed
# lines to the console. "connect" is needed: a command file connects lazily.
# Only one reader makes sense (reading RTT consumes the data), so a new console
# first closes any console still running on APP_JLINK_RTT_PORT. The client starts
# only after JLinkExe has found the RTT control block (up to 10 s): input typed
# before that is lost.
file(WRITE ${CMAKE_BINARY_DIR}/hold.jlink "connect\nsleep 86400000\nexit\n")

add_custom_target(console
    COMMAND sh -c "pkill -f '^JLinkRTTClient -RTTTelnetPort ${APP_JLINK_RTT_PORT}' && echo 'closed the previous console'; pkill -f '^JLinkExe .*-RTTTelnetPort ${APP_JLINK_RTT_PORT} ' ; sleep 1; JLinkExe ${APP_JLINK_ARGS_TEXT} -autoconnect 1 -NoGui 1 -RTTTelnetPort ${APP_JLINK_RTT_PORT} -CommandFile ${CMAKE_BINARY_DIR}/hold.jlink > ${CMAKE_BINARY_DIR}/console-jlink.log 2>&1 & lPid=$!; trap 'kill $lPid 2>/dev/null' EXIT INT TERM; lWait=0; until grep -q 'Started data handling' ${CMAKE_BINARY_DIR}/console-jlink.log || [ $lWait -ge 100 ]; do sleep 0.1; lWait=$((lWait+1)); done; echo 'RTT ready, type a command (help lists them)'; JLinkRTTClient -RTTTelnetPort ${APP_JLINK_RTT_PORT}"
    USES_TERMINAL
    VERBATIM
)
