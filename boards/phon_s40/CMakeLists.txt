add_library(phon_board_phon_s40 STATIC
    src/phon_s40_board.c
    src/phon_s40_driver_curve.c
)

target_include_directories(phon_board_phon_s40 PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/../include"
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_board_phon_s40 PUBLIC
    phon_hal
    phon::proto
)

target_compile_features(phon_board_phon_s40 PUBLIC c_std_11)

add_library(phon_board ALIAS phon_board_phon_s40)
