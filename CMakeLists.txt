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
set_target_properties(buck_controller PROPERTIES POSITION_INDEPENDENT_CODE ON)

if(NOT CMAKE_CROSSCOMPILING)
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
endif()
