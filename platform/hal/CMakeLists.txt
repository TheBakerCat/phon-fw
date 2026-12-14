add_library(phon_hal INTERFACE)

target_include_directories(phon_hal INTERFACE
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_hal INTERFACE phon::proto)

target_compile_features(phon_hal INTERFACE c_std_11)
