# Reusable CMake package & host-verification helpers for Haylou S40 v2 modular firmware
#
# Enforces -Wall -Wextra -Werror across all firmware layers and wires ASan + UBSan
# automatically in Mode A (host verification).

include_guard(GLOBAL)

set(S40_STRICT_WARN_FLAGS -Wall -Wextra -Werror)

set(S40_HOST_SANITIZER_FLAGS "")
if(NOT S40_TARGET_BR50 AND S40_ENABLE_SANITIZERS)
    set(S40_HOST_SANITIZER_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer)
endif()

function(s40_apply_package_flags target_name)
    if(NOT TARGET ${target_name})
        return()
    endif()
    get_target_property(_type ${target_name} TYPE)
    if(_type STREQUAL "INTERFACE_LIBRARY")
        return()
    endif()
    target_compile_features(${target_name} PUBLIC c_std_11)
    target_compile_options(${target_name} PRIVATE ${S40_STRICT_WARN_FLAGS})
    if(NOT S40_TARGET_BR50)
        target_compile_options(${target_name} PRIVATE ${S40_HOST_SANITIZER_FLAGS} -g -O1)
        target_link_options(${target_name} PUBLIC ${S40_HOST_SANITIZER_FLAGS})
    endif()
endfunction()

function(s40_harden_packages)
    foreach(_pkg IN LISTS ARGN)
        s40_apply_package_flags(${_pkg})
    endforeach()
endfunction()

function(s40_add_package)
    cmake_parse_arguments(PKG "" "NAME" "SOURCES;DEPS" ${ARGN})
    add_library(${PKG_NAME} STATIC ${PKG_SOURCES})
    target_include_directories(${PKG_NAME} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    if(PKG_DEPS)
        target_link_libraries(${PKG_NAME} PUBLIC ${PKG_DEPS})
    endif()
    s40_apply_package_flags(${PKG_NAME})
endfunction()

function(s40_add_host_c_test target_name test_src)
    add_executable(${target_name} "${test_src}")
    target_link_libraries(${target_name} PRIVATE
        s40_app
        s40_proto
        s40_services
        s40_dsp
        s40_drivers
        s40_bsp
        s40_platform_sim
        s40_hal
        ${ARGN}
    )
    if(UNIX AND NOT APPLE)
        target_link_libraries(${target_name} PRIVATE m)
    endif()
    s40_apply_package_flags(${target_name})
    add_test(
        NAME ${target_name}
        COMMAND ${target_name}
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
endfunction()
