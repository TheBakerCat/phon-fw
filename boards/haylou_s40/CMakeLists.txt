add_library(s40_board_haylou_s40 STATIC
    src/haylou_s40_board.c
)

target_include_directories(s40_board_haylou_s40 PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/../include"
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(s40_board_haylou_s40 PUBLIC
    s40_hal
)

target_compile_features(s40_board_haylou_s40 PUBLIC c_std_11)

add_library(s40_board ALIAS s40_board_haylou_s40)
