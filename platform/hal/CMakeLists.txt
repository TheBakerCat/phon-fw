add_library(s40_hal INTERFACE)

target_include_directories(s40_hal INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(s40_hal INTERFACE phon::proto)

target_compile_features(s40_hal INTERFACE c_std_11)
