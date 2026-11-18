#ifndef S40_DSP_HEAD_GESTURES_H
#define S40_DSP_HEAD_GESTURES_H

/*
 * 3D Spatial Head Gesture (Nod, Shake) & 400 Hz Earcup Shell Double-Tap Classifier
 *
 * Pure C11 DSP classifier operating in S40 earcup frame (-X=Up, -Y=Forward, -Z=Right).
 */

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    S40_GESTURE_NONE       = 0,
    S40_GESTURE_NOD        = 1,
    S40_GESTURE_SHAKE      = 2,
    S40_GESTURE_DOUBLE_TAP = 3,
    S40_GESTURE_PICKUP     = 4
} s40_gesture_t;

#define S40_GESTURE_MASK_NOD            (1u << 0)
#define S40_GESTURE_MASK_SHAKE          (1u << 1)
#define S40_GESTURE_MASK_DOUBLE_TAP     (1u << 2)
#define S40_GESTURE_MASK_PICKUP         (1u << 3)
#define S40_GESTURE_MASK_ALL            0x0Fu

typedef struct {
    float    acc_up_g;
    float    acc_fwd_g;
    float    acc_right_g;
    float    gyro_pitch_dps;
    float    gyro_roll_dps;
    float    gyro_yaw_dps;
    uint32_t timestamp_ms;
    bool     has_gyro;
} s40_motion_frame_t;

void          s40_gestures_reset(void);
void          s40_gestures_set_mask(uint8_t gestures_mask);
uint8_t       s40_gestures_get_mask(void);

s40_gesture_t s40_gestures_feed_frame(const s40_motion_frame_t *frame);
s40_gesture_t s40_gestures_feed_sample(float acc_up_g, float acc_fwd_g, float acc_right_g,
                                       float gyro_pitch_dps, float gyro_roll_dps,
                                       float gyro_yaw_dps, uint32_t timestamp_ms,
                                       bool has_gyro);

#ifdef __cplusplus
}
#endif

#endif /* S40_DSP_HEAD_GESTURES_H */
