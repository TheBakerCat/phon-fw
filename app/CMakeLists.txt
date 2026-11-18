add_library(s40_app STATIC
    src/headset_app.c
    src/main.c
)

target_include_directories(s40_app PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(s40_app PUBLIC
    s40_proto
    s40_services
    s40_dsp
    s40_drivers
    s40_bsp
    s40_hal
)

target_compile_features(s40_app PUBLIC c_std_11)
