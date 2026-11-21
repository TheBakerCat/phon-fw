/*
 * Minimal LTO Root Symbol List for Clean-Slate Haylou S40 Firmware (JL7083F6 / br50)
 * Preprocessed via `clang -E -P -D__LD__` into `build-br50/s40_used_list.used`.
 *
 * Explicitly omits RCSP, SPP, TWS, SpatialAudio, SomatosensoryControl, update.a,
 * LHDC, FLAC/APE/WMA/M4A, FindMy, Google Fast Pair, DMA, and Tuya bloat.
 */

app_main
setup_arch
cpu_assert
s40_wrap_power_early_flowing
__wrap_exception_analyze
s40_early_boot
s40_app_init
s40_app_tick
board_power_init
board_charge_init
power_later_flowing
bt_fre_offset_storage_init
gpio_config_init
gpio_config_uninit
gpadc_init
gpio_config_soft_poweroff
lpctmu_is_sf_keep
bt_event_update_to_user
bt_get_mac_addr
bt_get_local_name
bt_get_pin_code
s40_usb_lp_target
task_info_table
btif_table
config_audio_dac_output_mode
adc_platform_cfg_table
adc_private_param
usb_device_mode
cdc_set_wakeup_handler
custom_hid_tx_data

/* Classic Bluetooth SDP Service Discovery Records (.sdp_record_item) */
pnp_sdp_record_item
a2dp_sdp_record_item
arp_ct_sdp_record_item
arp_ta_sdp_record_item
hfp_sdp_record_item
sdp_pnp_service_data
sdp_a2dp_service_data
sdp_avctp_ct_service_data
sdp_avctp_ta_service_data
sdp_hfp_service_data

/* Core 24-bit jlstream Graph Nodes & Codec Plugs (SBC / AAC / LDAC / LC3 / HFP) */
source_node_adapter
a2dp_file_plug
esco_file_plug
s40_hfp_adc_plug
s40_lea_source_plug
esco_tx_adapter
dac_node_adapter
decoder_node_adapter
plc_node_adapter
volume_node_adapter
encoder_node_adapter
mixer_node_adapter
resample_node_adapter
bt_audio_sync_node_adapter
clk_sync_node_adapter
tone_file_plug
key_tone_file_plug
ring_file_plug
eq_node_adapter
s40_peq_node_adapter
limiter_node_adapter
gain_node_adapter
convert_node_adapter
convert_data_round_node_adapter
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
sdfile_vfs_ops
