# Mode A Host Verification Suite (HAL Isolation + C11 ASan/UBSan + Python Packer/CLI)

# 0. Strict HAL Isolation Gate (zero silicon/SDK/SFR leaks above platform/)
find_program(PHON_GREP_EXEC grep REQUIRED)
file(WRITE "${CMAKE_BINARY_DIR}/check_isolation.cmake"
[=[
execute_process(
    COMMAND "${GREP_EXEC}" -rnE "CONFIG_CPU_BR50|CONFIG_CPU_BR28|PHON_HOST_TEST|PHON_PLATFORM_BR50|PHON_PLATFORM_BR28|asm/includes\.h|system/includes\.h|JL_PORT|JL_SFC|JL_UART|JL_AUDIO"
        "${SRC}/boards" "${SRC}/bsp" "${SRC}/drivers" "${SRC}/dsp"
        "${SRC}/services" "${SRC}/proto" "${SRC}/app"
    RESULT_VARIABLE rc
    OUTPUT_VARIABLE out
    ERROR_QUIET
)
if(rc EQUAL 0)
    message(FATAL_ERROR
        "HAL isolation VIOLATED (found target/SDK/SFR leak above platform/):\n${out}")
endif()
message(STATUS "HAL isolation OK: 0 matches in boards/bsp/drivers/dsp/services/proto/app")
]=]
)
add_test(
    NAME check_hal_isolation
    COMMAND "${CMAKE_COMMAND}"
        "-DGREP_EXEC=${PHON_GREP_EXEC}"
        "-DSRC=${CMAKE_SOURCE_DIR}"
        -P "${CMAKE_BINARY_DIR}/check_isolation.cmake"
)

# 1. Modular Package Unit Tests (Layers 1..5 over deterministic platform/sim)
phon_add_host_c_test(test_biquad_and_peq         "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_biquad_and_peq.c")
phon_add_host_c_test(test_peq_studio             "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_peq_studio.c")
phon_add_host_c_test(test_psychoacoustics        "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_psychoacoustics.c")
phon_add_host_c_test(test_convolver_and_ir       "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_convolver_and_ir.c")
phon_add_host_c_test(test_limiter_plc            "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_limiter_plc.c")
phon_add_host_c_test(test_ldac_dec               "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_ldac_dec.c")
phon_add_host_c_test(test_lc3_dec                "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_lc3_dec.c")
phon_add_host_c_test(test_src_polyphase          "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_src_polyphase.c")
phon_add_host_c_test(test_phon_audio_graph        "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_phon_audio_graph.c")
phon_add_host_c_test(test_crypto                 "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_crypto.c")
phon_add_host_c_test(test_r0b_r5b_bridges        "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_r0b_r5b_bridges.c")
phon_add_host_c_test(test_r0c_r5c_bridges        "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_r0c_r5c_bridges.c")
phon_add_host_c_test(test_kv_store_peq_stress    "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_kv_store.c")
phon_add_host_c_test(test_touch_and_led          "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_touch_and_led.c")
phon_add_host_c_test(test_smart_anc_dsp          "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_smart_anc_dsp.c")
phon_add_host_c_test(test_anc_coeff_layout      "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_anc_coeff_layout.c")
phon_add_host_c_test(test_cue_synth              "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_cue_synth.c")
phon_add_host_c_test(test_pcm                    "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_pcm.c")
phon_add_host_c_test(test_pcm_utils              "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_pcm_utils.c")
phon_add_host_c_test(test_icm42607p_and_gestures "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_icm42607p_and_gestures.c")
phon_add_host_c_test(test_ota_and_tentative      "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_ota_and_tentative.c")
phon_add_host_c_test(test_battery_and_sleep      "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_battery_and_sleep.c")
phon_add_host_c_test(test_gatt_proto             "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_gatt_proto.c")
phon_add_host_c_test(test_fuzz_parsers           "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_fuzz_parsers.c")
phon_add_host_c_test(test_lea_and_auracast       "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_lea_and_auracast.c")
phon_add_host_c_test(test_open_le_audio_profile  "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_open_le_audio_profile.c")
phon_add_host_c_test(test_sbc_codec              "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_sbc_codec.c")
phon_add_host_c_test(test_jlvm_cfg               "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_jlvm_cfg.c")
phon_add_host_c_test(test_stream_bin_parser      "${CMAKE_CURRENT_SOURCE_DIR}/unit/test_stream_bin_parser.c")
target_compile_definitions(test_stream_bin_parser PRIVATE
    "PHON_TEST_STREAM_BIN_PATH=\"${CMAKE_SOURCE_DIR}/boards/phon_s40/assets/stream.bin\""
)

# 2. Full 7-Layer Headset Application Flow Integration Test
phon_add_host_c_test(test_headset_app_flow       "${CMAKE_CURRENT_SOURCE_DIR}/integration/test_headset_app_flow.c")

# 3. Plaintext 24-bit stream.bin Compiler & Native JLFS/UFW/OTA/CLI Python Suite
add_test(
    NAME test_stream_bin_verify
    COMMAND "${Python3_EXECUTABLE}" "${CMAKE_SOURCE_DIR}/tools/compile_stream_bin.py" --board phon_s40 --verify
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
add_test(
    NAME test_pack_and_stream
    COMMAND "${Python3_EXECUTABLE}" -m unittest discover -s "${CMAKE_CURRENT_SOURCE_DIR}" -p "test_*.py" -v
    WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
)
