add_library(phon_app STATIC
    src/headset_app.c
    src/main.c
)

target_include_directories(phon_app PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_app PUBLIC
    phon_fw_proto
    phon_services
    phon_dsp
    phon_drivers
    phon_bsp
    phon_hal
)

target_compile_features(phon_app PUBLIC c_std_11)
