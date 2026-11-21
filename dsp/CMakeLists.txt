add_library(s40_dsp STATIC
    src/biquad_sos.c
    src/s40_driver_curve.c
    src/peq_engine.c
    src/peq_df2t_ref.c
    src/pcm.c
    src/cue_synth.c
    src/head_gestures.c
)

target_include_directories(s40_dsp PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(s40_dsp PUBLIC c_std_11)
