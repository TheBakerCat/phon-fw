/*
 * Minimal LTO Root Symbol List for Clean-Slate Haylou S40 Firmware (JL7083F6 / br50)
 * Preprocessed via `clang -E -P -D__LD__` into `build-br50/s40_used_list.used`.
 *
 * Explicitly omits RCSP, SPP, TWS, SpatialAudio, SomatosensoryControl, update.a,
 * LHDC, FLAC/APE/WMA/M4A, FindMy, Google Fast Pair, DMA, and Tuya bloat.
 */

app_main
s40_early_boot_check
s40_bsp_init
s40_audio_init
s40_imu_p11_init
s40_bt_gatt_init
lpctmu_is_sf_keep

#ifdef S40_ENABLE_MEDIA_PLUGS
source_node_adapter
dac_node_adapter
decoder_node_adapter
encoder_node_adapter
mixer_node_adapter
resample_node_adapter
bt_audio_sync_node_adapter
clk_sync_node_adapter
adc_file_plug
tone_file_plug
key_tone_file_plug
ring_file_plug
eq_node_adapter
limiter_node_adapter
gain_node_adapter
convert_node_adapter
sbc_hwaccel
sbc_decoder_hw_plug
msbc_decoder_hw_plug
msbc_encoder_plug
aac_dec_plug
ldac_dec_plug
lc3_dec_plug
lc3_encoder_plug
capture_sync_adapter
cvsd_encoder_plug
cvsd_decoder_plug
pcm_dec_plug
a2dp_1sbc_codec_private
a2dp_2aac_sink_codec
a2dp_4ldac_sink_codec
nor_fs_vfs_ops
nor_sdfile_vfs_ops
#endif
