cmake_minimum_required(VERSION 3.20)
project(digital_buck_converter C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_program(BUCK_PYTHON NAMES python3 python
             HINTS ${CMAKE_SOURCE_DIR}/.venv/bin ${CMAKE_SOURCE_DIR}/.venv/Scripts REQUIRED)

set(GENERATED ${CMAKE_BINARY_DIR}/generated)
add_custom_command(
    OUTPUT ${GENERATED}/buck_config.h
    COMMAND ${BUCK_PYTHON} ${CMAKE_SOURCE_DIR}/scripts/generate_controller_config.py
            ${GENERATED}/buck_config.h
    DEPENDS config/parameters.json scripts/generate_controller_config.py
            python/buck/embedded.py python/buck/compensator.py python/buck/averaged.py)

add_library(buck_controller STATIC
    controller/src/compensator.c controller/src/controller.c ${GENERATED}/buck_config.h)
target_include_directories(buck_controller PUBLIC controller/include ${GENERATED})
target_compile_options(buck_controller PUBLIC
    -Wall -Wextra -Wpedantic -Wconversion -Wshadow -Wdouble-promotion -Werror)
if(NOT CMAKE_CROSSCOMPILING)
    set_target_properties(buck_controller PROPERTIES POSITION_INDEPENDENT_CODE ON)
    option(BUCK_SANITIZE "Build with address and undefined-behavior sanitizers" OFF)
    if(BUCK_SANITIZE)
        target_compile_options(buck_controller PUBLIC
            -fsanitize=address,undefined -fno-sanitize-recover=all)
        target_link_options(buck_controller PUBLIC -fsanitize=address,undefined)
    else()
        add_library(buck_host SHARED controller/host/bindings.c)
        target_link_libraries(buck_host PRIVATE buck_controller)
    endif()

    enable_testing()
    add_executable(test_controller controller/tests/test_controller.c)
    target_link_libraries(test_controller PRIVATE buck_controller)
    target_compile_options(test_controller PRIVATE -Wno-double-promotion)
    add_test(NAME controller COMMAND test_controller)

    add_executable(test_telemetry firmware/tests/test_telemetry.c firmware/src/telemetry.c)
    target_include_directories(test_telemetry PRIVATE firmware/include)
    target_link_libraries(test_telemetry PRIVATE buck_controller)
    add_test(NAME telemetry COMMAND test_telemetry)
else()
    enable_language(ASM)
    set(CMSIS ${CMAKE_SOURCE_DIR}/.tools/cmsis CACHE PATH "CMSIS core and STM32G4 device files")
    option(BUCK_USE_FLOAT "Run the floating-point compensator" OFF)

    add_executable(buck_firmware
        firmware/src/main.c firmware/src/board.c firmware/src/power.c firmware/src/control.c
        firmware/src/telemetry.c
        ${CMSIS}/cmsis-device-g4/Source/Templates/gcc/startup_stm32g474xx.s)
    set_target_properties(buck_firmware PROPERTIES SUFFIX .elf
        LINK_DEPENDS ${CMAKE_SOURCE_DIR}/firmware/stm32g474re.ld)
    target_compile_definitions(buck_firmware PRIVATE STM32G474xx
        $<$<BOOL:${BUCK_USE_FLOAT}>:BUCK_USE_FLOAT>)
    target_include_directories(buck_firmware PRIVATE firmware/include)
    target_include_directories(buck_firmware SYSTEM PRIVATE
        ${CMSIS}/cmsis-device-g4/Include ${CMSIS}/cmsis-core/Core/Include)
    target_link_libraries(buck_firmware PRIVATE buck_controller)
    target_link_options(buck_firmware PRIVATE
        -T${CMAKE_SOURCE_DIR}/firmware/stm32g474re.ld -Wl,-Map=buck_firmware.map
        -Wl,--print-memory-usage)
    add_custom_command(TARGET buck_firmware POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:buck_firmware> buck_firmware.bin)
endif()
