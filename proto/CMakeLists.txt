add_library(s40_proto STATIC
    src/gatt_codec.c
    src/gatt_ops_peq_ota.c
    src/gatt_ops_smart_anc.c
    src/gatt_ops_studio_fx.c
    src/gatt_dispatcher.c
)

target_include_directories(s40_proto PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(s40_proto PUBLIC
    s40_services
    s40_common_util
)

target_compile_features(s40_proto PUBLIC c_std_11)
