if(PHON_TARGET_BR50 OR PHON_TARGET_BR28)
    set(_PHON_SW_REF_DEFAULT OFF)
else()
    set(_PHON_SW_REF_DEFAULT ON)
endif()
option(PHON_PEQ_ENABLE_SW_REF "Compile host DF2T/crossfade reference state (~5.5 KiB BSS)" ${_PHON_SW_REF_DEFAULT})

set(_PHON_DSP_SRCS
    src/biquad_sos.c
    src/peq_driver_curve.c
    src/peq_engine.c
    src/peq_studio.c
    src/loudness.c
    src/spatial_bs2b.c
    src/psycho_fx.c
    src/convolver.c
    src/ir_loader.c
    src/limiter_plc.c
    src/pcm.c
    src/pcm_utils.c
    src/bt_timestamp.c
    src/cue_synth.c
    src/ldac_dec.c
    src/sbc_codec.c
    src/lc3_tables.c
    src/lc3_common.c
    src/lc3_dec.c
    src/lc3_enc.c
    src/src_polyphase.c
    src/phon_audio_graph.c
    src/head_gestures.c
    src/smart_anc_cfg.c
    src/smart_anc_env.c
    src/smart_anc_hum.c
    src/smart_anc_fit.c
)
if(PHON_PEQ_ENABLE_SW_REF)
    list(APPEND _PHON_DSP_SRCS src/peq_df2t_ref.c)
endif()

add_library(phon_dsp STATIC ${_PHON_DSP_SRCS})

if(PHON_TARGET_BR50 OR PHON_TARGET_BR28)
    # Override global -Oz size flag for real-time LC3 codec hot loops (keeps <= 512 B stack guard).
    set_source_files_properties(
        src/lc3_common.c
        src/lc3_dec.c
        src/lc3_enc.c
        PROPERTIES COMPILE_OPTIONS "-O2"
    )
endif()

target_compile_definitions(phon_dsp PUBLIC
    $<$<NOT:$<BOOL:${PHON_PEQ_ENABLE_SW_REF}>>:PHON_PEQ_ENABLE_SW_REF=0>
)

target_include_directories(phon_dsp PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_dsp PUBLIC
    phon_board
)

target_compile_features(phon_dsp PUBLIC c_std_11)
