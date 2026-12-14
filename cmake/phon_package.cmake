# Reusable CMake package & host-verification helpers for modular Phon firmware
#
# Enforces -Wall -Wextra -Werror across all firmware layers and wires ASan + UBSan
# automatically in Mode A (host verification).

include_guard(GLOBAL)

set(PHON_STRICT_WARN_FLAGS -Wall -Wextra -Werror)

set(PHON_HOST_SANITIZER_FLAGS "")
if(NOT PHON_TARGET_PI32V2 AND PHON_ENABLE_SANITIZERS)
    set(PHON_HOST_SANITIZER_FLAGS -fsanitize=address,undefined -fno-omit-frame-pointer)
endif()

function(phon_apply_package_flags target_name)
    if(NOT TARGET ${target_name})
        return()
    endif()
    get_target_property(_type ${target_name} TYPE)
    if(_type STREQUAL "INTERFACE_LIBRARY")
        return()
    endif()
    target_compile_features(${target_name} PUBLIC c_std_11)
    target_compile_options(${target_name} PRIVATE ${PHON_STRICT_WARN_FLAGS})
    if(NOT PHON_TARGET_PI32V2)
        target_compile_options(${target_name} PRIVATE ${PHON_HOST_SANITIZER_FLAGS} -g -O1)
        target_link_options(${target_name} PUBLIC ${PHON_HOST_SANITIZER_FLAGS})
    endif()
endfunction()

function(phon_harden_packages)
    foreach(_pkg IN LISTS ARGN)
        phon_apply_package_flags(${_pkg})
    endforeach()
endfunction()

function(phon_add_package)
    cmake_parse_arguments(PKG "" "NAME" "SOURCES;DEPS" ${ARGN})
    add_library(${PKG_NAME} STATIC ${PKG_SOURCES})
    target_include_directories(${PKG_NAME} PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/include")
    if(PKG_DEPS)
        target_link_libraries(${PKG_NAME} PUBLIC ${PKG_DEPS})
    endif()
    set_target_properties(${PKG_NAME} PROPERTIES LINK_INTERFACE_MULTIPLICITY 3)
    phon_apply_package_flags(${PKG_NAME})
endfunction()

function(phon_add_host_c_test target_name test_src)
    add_executable(${target_name} "${test_src}")
    if(UNIX AND NOT APPLE)
        target_link_libraries(${target_name} PRIVATE
            -Wl,--start-group
            phon_app
            phon_fw_proto
            phon_services
            phon_dsp
            phon_drivers
            phon_bsp
            ${PHON_BOARD_TARGET}
            phon_common_util
            ${PHON_PLATFORM_BACKEND}
            ${ARGN}
            -Wl,--end-group
            m
        )
    else()
        target_link_libraries(${target_name} PRIVATE
            phon_core
            phon_platform_sim
            ${ARGN}
        )
    endif()
    phon_apply_package_flags(${target_name})
    add_test(
        NAME ${target_name}
        COMMAND ${target_name}
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
    )
endfunction()
