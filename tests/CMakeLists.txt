# Mode A Host Verification Suite (HAL Isolation + C11 ASan/UBSan + Python Packer/CLI)

# 0. Strict HAL Isolation Gate (zero CONFIG_CPU_BR50 / S40_HOST_TEST in Layers 1..6)
find_program(S40_GREP_EXEC grep REQUIRED)
file(WRITE "${CMAKE_BINARY_DIR}/check_isolation.cmake"
[=[
execute_process(
    COMMAND "${GREP_EXEC}" -rnE "CONFIG_CPU_BR50|S40_HOST_TEST"
        "${SRC}/bsp" "${SRC}/drivers" "${SRC}/dsp"
        "${SRC}/services" "${SRC}/proto" "${SRC}/app"
    RESULT_VARIABLE rc
    OUTPUT_VARIABLE out
    ERROR_QUIET
)
if(rc EQUAL 0)
    message(FATAL_ERROR
        "HAL isolation VIOLATED (found CONFIG_CPU_BR50 or S40_HOST_TEST):\n${out}")
endif()
message(STATUS "HAL isolation OK: 0 matches in bsp/drivers/dsp/services/proto/app")
]=]
)
add_test(
    NAME check_hal_isolation
    COMMAND "${CMAKE_COMMAND}"
        "-DGREP_EXEC=${S40_GREP_EXEC}"
        "-DSRC=${CMAKE_SOURCE_DIR}"
        -P "${CMAKE_BINARY_DIR}/check_isolation.cmake"
)

# 1. Modular Package Unit Tests (Layers 1..5 over deterministic platform/sim)
s40_add_host_c_test(test_biquad_and_peq         "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_biquad_and_peq.c")
s40_add_host_c_test(test_smart_anc_dsp          "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_smart_anc_dsp.c")
s40_add_host_c_test(test_anc_coeff_layout      "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_anc_coeff_layout.c")
s40_add_host_c_test(test_cue_synth              "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_cue_synth.c")
s40_add_host_c_test(test_pcm                    "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_pcm.c")
s40_add_host_c_test(test_icm42607p_and_gestures "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_icm42607p_and_gestures.c")
s40_add_host_c_test(test_ota_and_tentative      "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_ota_and_tentative.c")
s40_add_host_c_test(test_battery_and_sleep      "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_battery_and_sleep.c")
s40_add_host_c_test(test_gatt_proto             "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_gatt_proto.c")
s40_add_host_c_test(test_lea_and_auracast       "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_lea_and_auracast.c")

# 2. Full 7-Layer Headset Application Flow Integration Test
s40_add_host_c_test(test_headset_app_flow       "${CMAKE_CURRENT_SOURCE_DIR}/integration/test_headset_app_flow.c")

# 3. Plaintext 24-bit stream.bin Compiler & Native JLFS/UFW/OTA/CLI Python Suite
add_test(
    NAME test_stream_bin_verify
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tools/compile_stream_bin.py" --verify
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
add_test(
    NAME test_pack_and_stream
    COMMAND "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}" -p "test_*.py" -v
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
