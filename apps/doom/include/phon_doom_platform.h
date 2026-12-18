#ifndef PHON_DOOM_PLATFORM_H
#define PHON_DOOM_PLATFORM_H

/*
 * Internal bridge contract between the portable id Tech 1 engine (apps/doom/engine/)
 * and the Phon OS pure-C11 HAL backend (apps/doom/src/).
 *
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* WAD compression codec tags stored in LZ4TOC lump */
#define PHON_WAD_CODEC_RAW         0u
#define PHON_WAD_CODEC_LZ4         1u
#define PHON_WAD_CODEC_COLPOOL_LZ4 2u
#define PHON_WAD_CODEC_IMA_ADPCM   3u

/* Raw LZ4 block decompression (MaskROM on BR50, pure C11 on host sim). */
int phon_doom_lz4_decompress(const uint8_t *src, uint8_t *dst,
                             int comp_size, int raw_size);

/* Chunked LZ4 COLPOOL LRU cache (replaces raw 362 KB texcolpool pointer). */
void phon_doom_colpool_init(const uint8_t *xip_data, uint32_t comp_size,
                            uint8_t codec);
const uint8_t *phon_doom_colpool_fetch(uint16_t col_id);

/* Advance frame counter for frame-pinned W_CacheLumpNum LRU cache. */
void phon_doom_wad_begin_frame(void);

/* Direct raw XIP pointer + TOC metadata lookup (used by COLPOOL & ADPCM SFX). */
const uint8_t *phon_doom_wad_get_raw(int lump, uint32_t *out_comp_size,
                                     uint32_t *out_raw_size, uint8_t *out_codec);

/* Engine diagnostics log sink (routed safely away from ANSI video stream). */
void phon_doom_log_write(const char *s, unsigned int len);
void phon_doom_idle_yield(void);

/* Dual-core video, audio, and input subsystems (apps/doom/src/). */
void phon_doom_video_init(void);
void phon_doom_video_present(const uint8_t *fb_240x160, const uint16_t *pal_rgb15);
void phon_doom_video_core1_step(void);
void phon_doom_video_cycle_mode(void);
void phon_doom_video_set_mode(uint8_t mode);
uint32_t phon_doom_video_get_frames_sent(void);
uint32_t phon_doom_video_get_frames_rendered(void);
uint32_t phon_doom_video_get_fps_x10(void);

void phon_doom_input_init(bool imu_ready);
void phon_doom_input_poll(void);
void phon_doom_input_recenter_gyro(void);
void phon_doom_input_toggle_gyro(void);
bool phon_doom_input_is_gyro_enabled(void);
int  phon_doom_input_get_gyro_turn(void);
bool phon_doom_input_rollback_requested(void);
void phon_doom_input_clear_rollback(void);
bool phon_doom_input_dfu_requested(void);
bool phon_doom_input_quit_requested(void);
uint8_t phon_doom_get_active_bank_num(void);
uint8_t phon_doom_get_current_map(void);
void phon_doom_warp_next_map(void);

void phon_doom_audio_init(void);
void phon_doom_audio_core1_step(void);
void phon_doom_audio_set_volume(uint8_t pct);
uint8_t phon_doom_audio_get_volume(void);
uint32_t phon_doom_audio_get_frames_mixed(void);

/* Stepwise & continuous entry points of the id Tech 1 engine. */
void phon_doom_engine_init(void);
void phon_doom_engine_step(void);
void phon_doom_engine_run(void);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DOOM_PLATFORM_H */
