/*
 * Minimal LTO Root Symbol List for Phon S40 Firmware (JL7083F6 / br50)
 * Preprocessed via `clang -E -P -D__LD__` into `build-br50/phon_used_list.used`.
 *
 * Explicitly omits RCSP, SPP, TWS, SpatialAudio, SomatosensoryControl, update.a,
 * LHDC, FLAC/APE/WMA/M4A, FindMy, Google Fast Pair, DMA, and Tuya bloat.
 */

app_main
setup_arch
cpu_assert
phon_wrap_power_early_flowing
__wrap_exception_analyze
phon_early_boot
phon_app_init
phon_app_tick
board_power_init
board_charge_init
power_later_flowing
#if PHON_ENABLE_BT
bt_fre_offset_storage_init
#endif
gpio_config_init
gpio_config_uninit
gpadc_init
gpio_config_soft_poweroff
lpctmu_is_sf_keep
#if PHON_ENABLE_BT
bt_event_update_to_user
bt_get_mac_addr
bt_get_local_name
bt_get_pin_code
#endif
phon_usb_lp_target
task_info_table
#if PHON_ENABLE_BT
btif_table
#endif
config_audio_dac_output_mode
#if PHON_ENABLE_ANC || PHON_ENABLE_AUDIO_CODECS
adc_platform_cfg_table
adc_private_param
#endif
usb_device_mode
cdc_set_wakeup_handler
#if PHON_ENABLE_AUDIO_CODECS
custom_hid_tx_data
#endif

#if PHON_ENABLE_BT
/* Classic Bluetooth SDP Service Discovery Records (.sdp_record_item) */
pnp_sdp_record_item
a2dp_sdp_record_item
arp_ct_sdp_record_item
arp_ta_sdp_record_item
hfp_sdp_record_item
g_phon_sdp_pnp_record
sdp_a2dp_service_data
sdp_avctp_ct_service_data
sdp_avctp_ta_service_data
sdp_hfp_service_data
#endif

#if PHON_ENABLE_AUDIO_CODECS
/* Core 24-bit jlstream Graph Nodes & Codec Plugs (SBC / AAC / LDAC / LC3 / HFP) */
source_node_adapter
a2dp_file_plug
esco_file_plug
phon_hfp_adc_plug
phon_lea_source_plug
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
eq_node_adapter
phon_peq_node_adapter
limiter_node_adapter
convert_node_adapter
convert_data_round_node_adapter
sbc_decoder_sw_plug
msbc_decoder_sw_plug
msbc_encoder_plug
aac_dec_plug
ldac_dec_plug
lc3_dec_plug
cvsd_encoder_plug
cvsd_decoder_plug
pcm_dec_plug
a2dp_1sbc_codec_private
a2dp_2aac_sink_codec
a2dp_4ldac_sink_codec
#endif
