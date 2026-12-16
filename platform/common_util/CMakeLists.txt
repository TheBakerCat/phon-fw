add_library(phon_common_util STATIC
    src/ringbuf.c
    src/crc32.c
    src/kv_store.c
    src/jlfs_ro.c
    src/jlvm_cfg.c
    src/crypto.c
    src/crypto_bt.c
    src/fmt.c
    src/icsd_compat.c
    src/r0b_compat.c
    src/le_audio_gatt_db.c
    src/le_audio_services.c
    src/stream_bin.c
)

target_include_directories(phon_common_util PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_compile_features(phon_common_util PUBLIC c_std_11)
