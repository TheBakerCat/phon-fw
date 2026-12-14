if(S40_TARGET_BR50 OR S40_TARGET_BR28)
    set(_S40_SW_REF_DEFAULT OFF)
else()
    set(_S40_SW_REF_DEFAULT ON)
endif()
option(S40_PEQ_ENABLE_SW_REF "Compile host DF2T/crossfade reference state (~5.5 KiB BSS)" ${_S40_SW_REF_DEFAULT})

set(_S40_DSP_SRCS
    src/biquad_sos.c
    src/s40_driver_curve.c
    src/peq_engine.c
    src/peq_studio.c
    src/loudness.c
    src/spatial_bs2b.c
    src/psycho_fx.c
    src/convolver.c
    src/ir_loader.c
    src/limiter_plc.c
    src/pcm.c
    src/cue_synth.c
    src/ldac_dec.c
    src/lc3_tables.c
    src/lc3_dec.c
    src/src_polyphase.c
    src/phon_audio_graph.c
    src/head_gestures.c
    src/smart_anc_cfg.c
    src/smart_anc_env.c
    src/smart_anc_hum.c
    src/smart_anc_fit.c
)
if(S40_PEQ_ENABLE_SW_REF)
    list(APPEND _S40_DSP_SRCS src/peq_df2t_ref.c)
endif()

add_library(s40_dsp STATIC ${_S40_DSP_SRCS})

target_compile_definitions(s40_dsp PUBLIC
    $<$<NOT:$<BOOL:${S40_PEQ_ENABLE_SW_REF}>>:S40_PEQ_ENABLE_SW_REF=0>
)

target_include_directories(s40_dsp PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(s40_dsp PUBLIC c_std_11)
