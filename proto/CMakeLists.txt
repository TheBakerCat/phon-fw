add_library(phon_fw_proto STATIC
    src/gatt_codec.c
    src/gatt_ops_peq_ota.c
    src/gatt_ops_smart_anc.c
    src/gatt_ops_studio_fx.c
    src/gatt_dispatcher.c
)

target_include_directories(phon_fw_proto PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(phon_fw_proto PUBLIC
    phon_services
    phon_common_util
)

target_compile_features(phon_fw_proto PUBLIC c_std_11)
