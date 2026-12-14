#ifndef PHON_DSP_HEAD_GESTURES_H
#define PHON_DSP_HEAD_GESTURES_H

/*
 * 3D Spatial Head Gesture (Nod, Shake) & 400 Hz Earcup Shell Double-Tap Classifier
 *
 * Pure C11 DSP classifier operating in S40 earcup frame (-X=Up, -Y=Forward, -Z=Right).
 */

#include <stdbool.h>
#include <stdint.h>

#include "phon/proto/gatt_wire.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float    acc_up_g;
    float    acc_fwd_g;
    float    acc_right_g;
    float    gyro_pitch_dps;
    float    gyro_roll_dps;
    float    gyro_yaw_dps;
    uint32_t timestamp_ms;
    bool     has_gyro;
} phon_motion_frame_t;

void          phon_gestures_reset(void);
void          phon_gestures_set_mask(uint8_t gestures_mask);
uint8_t       phon_gestures_get_mask(void);

phon_gesture_t phon_gestures_feed_frame(const phon_motion_frame_t *frame);
phon_gesture_t phon_gestures_feed_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                       float gyro_pitch_dps, float gyro_roll_dps,
                                       float gyro_yaw_dps, uint32_t timestamp_ms,
                                       bool has_gyro);

#ifdef __cplusplus
}
#endif

#endif /* PHON_DSP_HEAD_GESTURES_H */
