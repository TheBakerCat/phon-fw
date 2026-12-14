add_library(phon_board_generic_br28 STATIC
    src/generic_br28_board.c
)

target_include_directories(phon_board_generic_br28 PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/../include"
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_board_generic_br28 PUBLIC
    phon_hal
    phon::proto
)

target_compile_features(phon_board_generic_br28 PUBLIC c_std_11)

add_library(phon_board ALIAS phon_board_generic_br28)
