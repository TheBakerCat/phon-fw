/*
 * Short Partitioned Stereo UPOLS Convolver (512..1024 taps @ 48 kHz, C4)
 */

#include "phon/dsp/convolver.h"
#include "phon/dsp/biquad_sos.h"
#include "dsp_math.h"

#if defined(__GNUC__) || defined(__clang__)
#define PHON_CONV_NOINLINE __attribute__((noinline))
#else
#define PHON_CONV_NOINLINE
#endif

#define PHON_CONV_CFFT_N 256u /* N/2 complex FFT used to compute 512-pt real FFT */

static inline int16_t round_q15(float v)
{
    const float clamped = phon_dsp_clampf(v, -32767.0f, 32767.0f);
    return (int16_t)((clamped >= 0.0f) ? (clamped + 0.5f) : (clamped - 0.5f));
}

/* =========================================================================
 * Built-in Pure-Float32 In-Place 256-pt Complex & 512-pt Real Radix-2 FFT
 *   - 100% single-precision hardware FPU (+fprev1): ZERO double / soft-float
 *   - Twiddle & bit-reversal LUTs in .rodata Flash (0 B RAM)
 * ========================================================================= */

static const uint8_t k_bitrev256[PHON_CONV_CFFT_N] = {
      0u, 128u,  64u, 192u,  32u, 160u,  96u, 224u,  16u, 144u,  80u, 208u,  48u, 176u, 112u, 240u,
      8u, 136u,  72u, 200u,  40u, 168u, 104u, 232u,  24u, 152u,  88u, 216u,  56u, 184u, 120u, 248u,
      4u, 132u,  68u, 196u,  36u, 164u, 100u, 228u,  20u, 148u,  84u, 212u,  52u, 180u, 116u, 244u,
     12u, 140u,  76u, 204u,  44u, 172u, 108u, 236u,  28u, 156u,  92u, 220u,  60u, 188u, 124u, 252u,
      2u, 130u,  66u, 194u,  34u, 162u,  98u, 226u,  18u, 146u,  82u, 210u,  50u, 178u, 114u, 242u,
     10u, 138u,  74u, 202u,  42u, 170u, 106u, 234u,  26u, 154u,  90u, 218u,  58u, 186u, 122u, 250u,
      6u, 134u,  70u, 198u,  38u, 166u, 102u, 230u,  22u, 150u,  86u, 214u,  54u, 182u, 118u, 246u,
     14u, 142u,  78u, 206u,  46u, 174u, 110u, 238u,  30u, 158u,  94u, 222u,  62u, 190u, 126u, 254u,
      1u, 129u,  65u, 193u,  33u, 161u,  97u, 225u,  17u, 145u,  81u, 209u,  49u, 177u, 113u, 241u,
      9u, 137u,  73u, 201u,  41u, 169u, 105u, 233u,  25u, 153u,  89u, 217u,  57u, 185u, 121u, 249u,
      5u, 133u,  69u, 197u,  37u, 165u, 101u, 229u,  21u, 149u,  85u, 213u,  53u, 181u, 117u, 245u,
     13u, 141u,  77u, 205u,  45u, 173u, 109u, 237u,  29u, 157u,  93u, 221u,  61u, 189u, 125u, 253u,
      3u, 131u,  67u, 195u,  35u, 163u,  99u, 227u,  19u, 147u,  83u, 211u,  51u, 179u, 115u, 243u,
     11u, 139u,  75u, 203u,  43u, 171u, 107u, 235u,  27u, 155u,  91u, 219u,  59u, 187u, 123u, 251u,
      7u, 135u,  71u, 199u,  39u, 167u, 103u, 231u,  23u, 151u,  87u, 215u,  55u, 183u, 119u, 247u,
     15u, 143u,  79u, 207u,  47u, 175u, 111u, 239u,  31u, 159u,  95u, 223u,  63u, 191u, 127u, 255u,
};

/* cos(m * pi / 256) for m = 0..255 */
static const float k_tw512_cos[PHON_CONV_CFFT_N] = {
    1.000000000e+00f, 9.999247018e-01f, 9.996988187e-01f, 9.993223846e-01f, 9.987954562e-01f, 9.981181129e-01f,
    9.972904567e-01f, 9.963126122e-01f, 9.951847267e-01f, 9.939069700e-01f, 9.924795346e-01f, 9.909026354e-01f,
    9.891765100e-01f, 9.873014182e-01f, 9.852776424e-01f, 9.831054874e-01f, 9.807852804e-01f, 9.783173707e-01f,
    9.757021300e-01f, 9.729399522e-01f, 9.700312532e-01f, 9.669764710e-01f, 9.637760658e-01f, 9.604305194e-01f,
    9.569403357e-01f, 9.533060404e-01f, 9.495281806e-01f, 9.456073254e-01f, 9.415440652e-01f, 9.373390119e-01f,
    9.329927988e-01f, 9.285060805e-01f, 9.238795325e-01f, 9.191138517e-01f, 9.142097557e-01f, 9.091679831e-01f,
    9.039892931e-01f, 8.986744657e-01f, 8.932243012e-01f, 8.876396204e-01f, 8.819212643e-01f, 8.760700942e-01f,
    8.700869911e-01f, 8.639728561e-01f, 8.577286100e-01f, 8.513551931e-01f, 8.448535652e-01f, 8.382247056e-01f,
    8.314696123e-01f, 8.245893028e-01f, 8.175848132e-01f, 8.104571983e-01f, 8.032075315e-01f, 7.958369046e-01f,
    7.883464276e-01f, 7.807372286e-01f, 7.730104534e-01f, 7.651672656e-01f, 7.572088465e-01f, 7.491363945e-01f,
    7.409511254e-01f, 7.326542717e-01f, 7.242470830e-01f, 7.157308253e-01f, 7.071067812e-01f, 6.983762494e-01f,
    6.895405447e-01f, 6.806009978e-01f, 6.715589548e-01f, 6.624157776e-01f, 6.531728430e-01f, 6.438315429e-01f,
    6.343932842e-01f, 6.248594881e-01f, 6.152315906e-01f, 6.055110414e-01f, 5.956993045e-01f, 5.857978575e-01f,
    5.758081914e-01f, 5.657318108e-01f, 5.555702330e-01f, 5.453249884e-01f, 5.349976199e-01f, 5.245896827e-01f,
    5.141027442e-01f, 5.035383837e-01f, 4.928981922e-01f, 4.821837721e-01f, 4.713967368e-01f, 4.605387110e-01f,
    4.496113297e-01f, 4.386162385e-01f, 4.275550934e-01f, 4.164295601e-01f, 4.052413140e-01f, 3.939920401e-01f,
    3.826834324e-01f, 3.713171940e-01f, 3.598950365e-01f, 3.484186802e-01f, 3.368898534e-01f, 3.253102922e-01f,
    3.136817404e-01f, 3.020059493e-01f, 2.902846773e-01f, 2.785196894e-01f, 2.667127575e-01f, 2.548656596e-01f,
    2.429801799e-01f, 2.310581083e-01f, 2.191012402e-01f, 2.071113762e-01f, 1.950903220e-01f, 1.830398880e-01f,
    1.709618888e-01f, 1.588581433e-01f, 1.467304745e-01f, 1.345807085e-01f, 1.224106752e-01f, 1.102222073e-01f,
    9.801714033e-02f, 8.579731234e-02f, 7.356456360e-02f, 6.132073630e-02f, 4.906767433e-02f, 3.680722294e-02f,
    2.454122852e-02f, 1.227153829e-02f, 0.000000000e+00f, -1.227153829e-02f, -2.454122852e-02f, -3.680722294e-02f,
    -4.906767433e-02f, -6.132073630e-02f, -7.356456360e-02f, -8.579731234e-02f, -9.801714033e-02f, -1.102222073e-01f,
    -1.224106752e-01f, -1.345807085e-01f, -1.467304745e-01f, -1.588581433e-01f, -1.709618888e-01f, -1.830398880e-01f,
    -1.950903220e-01f, -2.071113762e-01f, -2.191012402e-01f, -2.310581083e-01f, -2.429801799e-01f, -2.548656596e-01f,
    -2.667127575e-01f, -2.785196894e-01f, -2.902846773e-01f, -3.020059493e-01f, -3.136817404e-01f, -3.253102922e-01f,
    -3.368898534e-01f, -3.484186802e-01f, -3.598950365e-01f, -3.713171940e-01f, -3.826834324e-01f, -3.939920401e-01f,
    -4.052413140e-01f, -4.164295601e-01f, -4.275550934e-01f, -4.386162385e-01f, -4.496113297e-01f, -4.605387110e-01f,
    -4.713967368e-01f, -4.821837721e-01f, -4.928981922e-01f, -5.035383837e-01f, -5.141027442e-01f, -5.245896827e-01f,
    -5.349976199e-01f, -5.453249884e-01f, -5.555702330e-01f, -5.657318108e-01f, -5.758081914e-01f, -5.857978575e-01f,
    -5.956993045e-01f, -6.055110414e-01f, -6.152315906e-01f, -6.248594881e-01f, -6.343932842e-01f, -6.438315429e-01f,
    -6.531728430e-01f, -6.624157776e-01f, -6.715589548e-01f, -6.806009978e-01f, -6.895405447e-01f, -6.983762494e-01f,
    -7.071067812e-01f, -7.157308253e-01f, -7.242470830e-01f, -7.326542717e-01f, -7.409511254e-01f, -7.491363945e-01f,
    -7.572088465e-01f, -7.651672656e-01f, -7.730104534e-01f, -7.807372286e-01f, -7.883464276e-01f, -7.958369046e-01f,
    -8.032075315e-01f, -8.104571983e-01f, -8.175848132e-01f, -8.245893028e-01f, -8.314696123e-01f, -8.382247056e-01f,
    -8.448535652e-01f, -8.513551931e-01f, -8.577286100e-01f, -8.639728561e-01f, -8.700869911e-01f, -8.760700942e-01f,
    -8.819212643e-01f, -8.876396204e-01f, -8.932243012e-01f, -8.986744657e-01f, -9.039892931e-01f, -9.091679831e-01f,
    -9.142097557e-01f, -9.191138517e-01f, -9.238795325e-01f, -9.285060805e-01f, -9.329927988e-01f, -9.373390119e-01f,
    -9.415440652e-01f, -9.456073254e-01f, -9.495281806e-01f, -9.533060404e-01f, -9.569403357e-01f, -9.604305194e-01f,
    -9.637760658e-01f, -9.669764710e-01f, -9.700312532e-01f, -9.729399522e-01f, -9.757021300e-01f, -9.783173707e-01f,
    -9.807852804e-01f, -9.831054874e-01f, -9.852776424e-01f, -9.873014182e-01f, -9.891765100e-01f, -9.909026354e-01f,
    -9.924795346e-01f, -9.939069700e-01f, -9.951847267e-01f, -9.963126122e-01f, -9.972904567e-01f, -9.981181129e-01f,
    -9.987954562e-01f, -9.993223846e-01f, -9.996988187e-01f, -9.999247018e-01f,
};

/* sin(m * pi / 256) for m = 0..255 */
static const float k_tw512_sin[PHON_CONV_CFFT_N] = {
    0.000000000e+00f, 1.227153829e-02f, 2.454122852e-02f, 3.680722294e-02f, 4.906767433e-02f, 6.132073630e-02f,
    7.356456360e-02f, 8.579731234e-02f, 9.801714033e-02f, 1.102222073e-01f, 1.224106752e-01f, 1.345807085e-01f,
    1.467304745e-01f, 1.588581433e-01f, 1.709618888e-01f, 1.830398880e-01f, 1.950903220e-01f, 2.071113762e-01f,
    2.191012402e-01f, 2.310581083e-01f, 2.429801799e-01f, 2.548656596e-01f, 2.667127575e-01f, 2.785196894e-01f,
    2.902846773e-01f, 3.020059493e-01f, 3.136817404e-01f, 3.253102922e-01f, 3.368898534e-01f, 3.484186802e-01f,
    3.598950365e-01f, 3.713171940e-01f, 3.826834324e-01f, 3.939920401e-01f, 4.052413140e-01f, 4.164295601e-01f,
    4.275550934e-01f, 4.386162385e-01f, 4.496113297e-01f, 4.605387110e-01f, 4.713967368e-01f, 4.821837721e-01f,
    4.928981922e-01f, 5.035383837e-01f, 5.141027442e-01f, 5.245896827e-01f, 5.349976199e-01f, 5.453249884e-01f,
    5.555702330e-01f, 5.657318108e-01f, 5.758081914e-01f, 5.857978575e-01f, 5.956993045e-01f, 6.055110414e-01f,
    6.152315906e-01f, 6.248594881e-01f, 6.343932842e-01f, 6.438315429e-01f, 6.531728430e-01f, 6.624157776e-01f,
    6.715589548e-01f, 6.806009978e-01f, 6.895405447e-01f, 6.983762494e-01f, 7.071067812e-01f, 7.157308253e-01f,
    7.242470830e-01f, 7.326542717e-01f, 7.409511254e-01f, 7.491363945e-01f, 7.572088465e-01f, 7.651672656e-01f,
    7.730104534e-01f, 7.807372286e-01f, 7.883464276e-01f, 7.958369046e-01f, 8.032075315e-01f, 8.104571983e-01f,
    8.175848132e-01f, 8.245893028e-01f, 8.314696123e-01f, 8.382247056e-01f, 8.448535652e-01f, 8.513551931e-01f,
    8.577286100e-01f, 8.639728561e-01f, 8.700869911e-01f, 8.760700942e-01f, 8.819212643e-01f, 8.876396204e-01f,
    8.932243012e-01f, 8.986744657e-01f, 9.039892931e-01f, 9.091679831e-01f, 9.142097557e-01f, 9.191138517e-01f,
    9.238795325e-01f, 9.285060805e-01f, 9.329927988e-01f, 9.373390119e-01f, 9.415440652e-01f, 9.456073254e-01f,
    9.495281806e-01f, 9.533060404e-01f, 9.569403357e-01f, 9.604305194e-01f, 9.637760658e-01f, 9.669764710e-01f,
    9.700312532e-01f, 9.729399522e-01f, 9.757021300e-01f, 9.783173707e-01f, 9.807852804e-01f, 9.831054874e-01f,
    9.852776424e-01f, 9.873014182e-01f, 9.891765100e-01f, 9.909026354e-01f, 9.924795346e-01f, 9.939069700e-01f,
    9.951847267e-01f, 9.963126122e-01f, 9.972904567e-01f, 9.981181129e-01f, 9.987954562e-01f, 9.993223846e-01f,
    9.996988187e-01f, 9.999247018e-01f, 1.000000000e+00f, 9.999247018e-01f, 9.996988187e-01f, 9.993223846e-01f,
    9.987954562e-01f, 9.981181129e-01f, 9.972904567e-01f, 9.963126122e-01f, 9.951847267e-01f, 9.939069700e-01f,
    9.924795346e-01f, 9.909026354e-01f, 9.891765100e-01f, 9.873014182e-01f, 9.852776424e-01f, 9.831054874e-01f,
    9.807852804e-01f, 9.783173707e-01f, 9.757021300e-01f, 9.729399522e-01f, 9.700312532e-01f, 9.669764710e-01f,
    9.637760658e-01f, 9.604305194e-01f, 9.569403357e-01f, 9.533060404e-01f, 9.495281806e-01f, 9.456073254e-01f,
    9.415440652e-01f, 9.373390119e-01f, 9.329927988e-01f, 9.285060805e-01f, 9.238795325e-01f, 9.191138517e-01f,
    9.142097557e-01f, 9.091679831e-01f, 9.039892931e-01f, 8.986744657e-01f, 8.932243012e-01f, 8.876396204e-01f,
    8.819212643e-01f, 8.760700942e-01f, 8.700869911e-01f, 8.639728561e-01f, 8.577286100e-01f, 8.513551931e-01f,
    8.448535652e-01f, 8.382247056e-01f, 8.314696123e-01f, 8.245893028e-01f, 8.175848132e-01f, 8.104571983e-01f,
    8.032075315e-01f, 7.958369046e-01f, 7.883464276e-01f, 7.807372286e-01f, 7.730104534e-01f, 7.651672656e-01f,
    7.572088465e-01f, 7.491363945e-01f, 7.409511254e-01f, 7.326542717e-01f, 7.242470830e-01f, 7.157308253e-01f,
    7.071067812e-01f, 6.983762494e-01f, 6.895405447e-01f, 6.806009978e-01f, 6.715589548e-01f, 6.624157776e-01f,
    6.531728430e-01f, 6.438315429e-01f, 6.343932842e-01f, 6.248594881e-01f, 6.152315906e-01f, 6.055110414e-01f,
    5.956993045e-01f, 5.857978575e-01f, 5.758081914e-01f, 5.657318108e-01f, 5.555702330e-01f, 5.453249884e-01f,
    5.349976199e-01f, 5.245896827e-01f, 5.141027442e-01f, 5.035383837e-01f, 4.928981922e-01f, 4.821837721e-01f,
    4.713967368e-01f, 4.605387110e-01f, 4.496113297e-01f, 4.386162385e-01f, 4.275550934e-01f, 4.164295601e-01f,
    4.052413140e-01f, 3.939920401e-01f, 3.826834324e-01f, 3.713171940e-01f, 3.598950365e-01f, 3.484186802e-01f,
    3.368898534e-01f, 3.253102922e-01f, 3.136817404e-01f, 3.020059493e-01f, 2.902846773e-01f, 2.785196894e-01f,
    2.667127575e-01f, 2.548656596e-01f, 2.429801799e-01f, 2.310581083e-01f, 2.191012402e-01f, 2.071113762e-01f,
    1.950903220e-01f, 1.830398880e-01f, 1.709618888e-01f, 1.588581433e-01f, 1.467304745e-01f, 1.345807085e-01f,
    1.224106752e-01f, 1.102222073e-01f, 9.801714033e-02f, 8.579731234e-02f, 7.356456360e-02f, 6.132073630e-02f,
    4.906767433e-02f, 3.680722294e-02f, 2.454122852e-02f, 1.227153829e-02f,
};

static PHON_CONV_NOINLINE void cfft256_inplace(float *buf, bool inverse)
{
    for (uint32_t i = 0u; i < PHON_CONV_CFFT_N; i++) {
        const uint32_t j = k_bitrev256[i];
        if (i < j) {
            const float tr     = buf[2u * i];
            const float ti     = buf[(2u * i) + 1u];
            buf[2u * i]        = buf[2u * j];
            buf[(2u * i) + 1u] = buf[(2u * j) + 1u];
            buf[2u * j]        = tr;
            buf[(2u * j) + 1u] = ti;
        }
    }

    /* Stage len = 2 (twiddle = 1 + 0j, zero multiplications) */
    for (uint32_t base = 0u; base < PHON_CONV_CFFT_N; base += 2u) {
        const uint32_t i0 = 2u * base;
        const float ur = buf[i0];
        const float ui = buf[i0 + 1u];
        const float vr = buf[i0 + 2u];
        const float vi = buf[i0 + 3u];
        buf[i0]      = ur + vr;
        buf[i0 + 1u] = ui + vi;
        buf[i0 + 2u] = ur - vr;
        buf[i0 + 3u] = ui - vi;
    }

    /* Stages len = 4..256 using .rodata float32 LUT twiddles */
    for (uint32_t len = 4u; len <= PHON_CONV_CFFT_N; len <<= 1u) {
        const uint32_t half = len >> 1u;
        const uint32_t step = PHON_CONV_CFFT_N / half;
        for (uint32_t k = 0u; k < half; k++) {
            const uint32_t m  = k * step;
            const float    wr = k_tw512_cos[m];
            const float    wi = inverse ? k_tw512_sin[m] : -k_tw512_sin[m];
            for (uint32_t base = 0u; base < PHON_CONV_CFFT_N; base += len) {
                const uint32_t i0 = 2u * (base + k);
                const uint32_t i1 = i0 + len;
                const float ur = buf[i0];
                const float ui = buf[i0 + 1u];
                const float vr = buf[i1];
                const float vi = buf[i1 + 1u];
                const float tr = (vr * wr) - (vi * wi);
                const float ti = (vr * wi) + (vi * wr);
                buf[i0]      = ur + tr;
                buf[i0 + 1u] = ui + ti;
                buf[i1]      = ur - tr;
                buf[i1 + 1u] = ui - ti;
            }
        }
    }

    if (inverse) {
        const float inv_n = 1.0f / (float)PHON_CONV_CFFT_N;
        for (uint32_t i = 0u; i < (2u * PHON_CONV_CFFT_N); i++) {
            buf[i] *= inv_n;
        }
    }
}

void phon_conv_rfft512_c11(float buf[PHON_CONV_FFT_BUF_LEN])
{
    if (buf == NULL) {
        return;
    }
    /* Compute 256-pt complex FFT of z[n] = x[2n] + j*x[2n+1] in-place */
    cfft256_inplace(buf, false);

    /* Unpack DC (k=0), Nyquist (k=256), and half-Nyquist (k=128) */
    const float z0r = buf[0];
    const float z0i = buf[1];
    buf[0]   = z0r + z0i;
    buf[1]   = 0.0f;
    buf[512] = z0r - z0i;
    buf[513] = 0.0f;
    buf[257] = -buf[257]; /* X[128] = conj(Z[128]) */

    for (uint32_t k = 1u; k < (PHON_CONV_CFFT_N >> 1u); k++) {
        const uint32_t k2 = PHON_CONV_CFFT_N - k;
        const float z1r = buf[2u * k];
        const float z1i = buf[(2u * k) + 1u];
        const float z2r = buf[2u * k2];
        const float z2i = buf[(2u * k2) + 1u];

        const float er   = 0.5f * (z1r + z2r);
        const float ei   = 0.5f * (z1i - z2i);
        const float or_v = 0.5f * (z1i + z2i);
        const float oi_v = -0.5f * (z1r - z2r);

        const float c  = k_tw512_cos[k];
        const float s  = k_tw512_sin[k];
        const float tr = (c * or_v) + (s * oi_v);
        const float ti = (c * oi_v) - (s * or_v);

        buf[2u * k]         = er + tr;
        buf[(2u * k) + 1u]  = ei + ti;
        buf[2u * k2]        = er - tr;
        buf[(2u * k2) + 1u] = ti - ei;
    }
}

void phon_conv_irfft512_c11(float buf[PHON_CONV_FFT_BUF_LEN])
{
    if (buf == NULL) {
        return;
    }
    const float x0   = buf[0];
    const float xnyq = buf[512];
    buf[0]   = 0.5f * (x0 + xnyq);
    buf[1]   = 0.5f * (x0 - xnyq);
    buf[257] = -buf[257]; /* Z[128] = conj(X[128]) */

    for (uint32_t k = 1u; k < (PHON_CONV_CFFT_N >> 1u); k++) {
        const uint32_t k2 = PHON_CONV_CFFT_N - k;
        const float x1r = buf[2u * k];
        const float x1i = buf[(2u * k) + 1u];
        const float x2r = buf[2u * k2];
        const float x2i = buf[(2u * k2) + 1u];

        const float er = 0.5f * (x1r + x2r);
        const float ei = 0.5f * (x1i - x2i);
        const float tr = 0.5f * (x1r - x2r);
        const float ti = 0.5f * (x1i + x2i);

        const float c    = k_tw512_cos[k];
        const float s    = k_tw512_sin[k];
        const float or_v = (c * tr) - (s * ti);
        const float oi_v = (c * ti) + (s * tr);

        buf[2u * k]         = er - oi_v;
        buf[(2u * k) + 1u]  = ei + or_v;
        buf[2u * k2]        = er + oi_v;
        buf[(2u * k2) + 1u] = or_v - ei;
    }

    cfft256_inplace(buf, true);
}

/* =========================================================================
 * FFT Dispatch (Hardware Callback with Zero-Dropout C11 Fallback)
 * ========================================================================= */

static void run_rfft512(phon_convolver_t *st)
{
    if (st->fft_ops.rfft512 != NULL &&
        st->fft_ops.rfft512(st->fft_ops.user_ctx, st->fft_work) == 0) {
        return;
    }
    phon_conv_rfft512_c11(st->fft_work);
}

static void run_irfft512(phon_convolver_t *st)
{
    if (st->fft_ops.irfft512 != NULL &&
        st->fft_ops.irfft512(st->fft_ops.user_ctx, st->fft_work) == 0) {
        return;
    }
    phon_conv_irfft512_c11(st->fft_work);
}

/* =========================================================================
 * Block-Floating-Point Q15 Spectrum Quantization & Complex MAC
 * ========================================================================= */

static PHON_CONV_NOINLINE void pack_spec_q15(const float buf[PHON_CONV_FFT_BUF_LEN],
                                            phon_conv_spec_t *out)
{
    float max_abs = phon_dsp_fmaxf(phon_dsp_fabsf(buf[0]), phon_dsp_fabsf(buf[512]));
    for (uint32_t i = 2u; i < PHON_CONV_FFT_SIZE; i++) {
        const float a = phon_dsp_fabsf(buf[i]);
        if (a > max_abs) {
            max_abs = a;
        }
    }
    if (max_abs < 1.0e-20f || !phon_dsp_isfinite_f32(max_abs)) {
        out->scale = 0.0f;
        memset(out->data, 0, sizeof(out->data));
        return;
    }
    out->scale = max_abs * (1.0f / 32767.0f);
    const float inv_s = 32767.0f / max_abs;
    out->data[0] = round_q15(buf[0] * inv_s);
    out->data[1] = round_q15(buf[512] * inv_s);
    for (uint32_t i = 2u; i < PHON_CONV_FFT_SIZE; i++) {
        out->data[i] = round_q15(buf[i] * inv_s);
    }
}

static PHON_CONV_NOINLINE void mac_spec_q15(float acc[PHON_CONV_FFT_BUF_LEN],
                                           const phon_conv_spec_t *x,
                                           const phon_conv_spec_t *h)
{
    const float s = x->scale * h->scale;
    if (s == 0.0f) {
        return;
    }
    acc[0]   += s * (float)x->data[0] * (float)h->data[0];
    acc[512] += s * (float)x->data[1] * (float)h->data[1];

    for (uint32_t i = 2u; i < PHON_CONV_FFT_SIZE; i += 2u) {
        const float xr = (float)x->data[i];
        const float xi = (float)x->data[i + 1u];
        const float hr = (float)h->data[i];
        const float hi = (float)h->data[i + 1u];
        acc[i]      += s * ((xr * hr) - (xi * hi));
        acc[i + 1u] += s * ((xr * hi) + (xi * hr));
    }
}

/* =========================================================================
 * UPOLS Block Execution (Stereo, Shared fft_work[514])
 * ========================================================================= */

static PHON_CONV_NOINLINE void process_upols_block(phon_convolver_t *st)
{
    const uint8_t head  = st->fdl_head;
    const uint8_t parts = st->num_partitions;

    for (uint32_t ch = 0u; ch < 2u; ch++) {
        /* 1. Assemble 512-sample overlap-save input [prev_in, io_buf] */
        memcpy(&st->fft_work[0],                   st->prev_in[ch], sizeof(float) * PHON_CONV_BLOCK_SIZE);
        memcpy(&st->fft_work[PHON_CONV_BLOCK_SIZE], st->io_buf[ch],  sizeof(float) * PHON_CONV_BLOCK_SIZE);
        st->fft_work[512] = 0.0f;
        st->fft_work[513] = 0.0f;

        /* Save current input block as next block's prev_in (also phase-aligned dry!) */
        memcpy(st->prev_in[ch], st->io_buf[ch], sizeof(float) * PHON_CONV_BLOCK_SIZE);

        /* 2. Forward 512-pt real FFT -> quantize into FDL[ch][head] */
        run_rfft512(st);
        pack_spec_q15(st->fft_work, &st->fdl[ch][head]);

        /* 3. Frequency-domain partitioned MAC across active partitions */
        memset(st->fft_work, 0, sizeof(st->fft_work));
        for (uint8_t p = 0u; p < parts; p++) {
            const uint8_t idx = (uint8_t)((head + PHON_CONV_MAX_PARTITIONS - p) &
                                          (PHON_CONV_MAX_PARTITIONS - 1u));
            mac_spec_q15(st->fft_work, &st->fdl[ch][idx], &st->ir_spec[ch][p]);
        }

        /* 4. Inverse 512-pt real FFT -> keep valid second half [256..511] in io_buf */
        run_irfft512(st);
        memcpy(st->io_buf[ch], &st->fft_work[PHON_CONV_BLOCK_SIZE],
               sizeof(float) * PHON_CONV_BLOCK_SIZE);
    }

    st->fdl_head = (uint8_t)((head + 1u) & (PHON_CONV_MAX_PARTITIONS - 1u));
}

/* =========================================================================
 * Public API
 * ========================================================================= */

static bool validate_cfg(const phon_convolver_cfg_t *cfg)
{
    if (cfg == NULL ||
        !phon_dsp_isfinite_f32(cfg->wet_mix) ||
        !phon_dsp_isfinite_f32(cfg->gain_db)) {
        return false;
    }
    return cfg->wet_mix >= 0.0f && cfg->wet_mix <= 1.0f &&
           cfg->gain_db >= -24.0f && cfg->gain_db <= 12.0f;
}

static void update_targets(phon_convolver_t *st)
{
    st->active_target = (st->cfg.enabled && st->ir_loaded != 0u) ? 1.0f : 0.0f;
    st->wet_target    = st->cfg.wet_mix;
    st->gain_target   = phon_dsp_db2mag(st->cfg.gain_db);
}

void phon_convolver_default_cfg(phon_convolver_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    cfg->enabled = false;
    cfg->wet_mix = 1.0f;
    cfg->gain_db = 0.0f;
}

int phon_convolver_init(phon_convolver_t *st,
                       uint32_t sample_rate_hz,
                       const phon_convolver_cfg_t *cfg)
{
    if (st == NULL || sample_rate_hz < 8000u || sample_rate_hz > 192000u) {
        return PHON_CONV_ERR_ARG;
    }
    phon_convolver_cfg_t def;
    if (cfg == NULL) {
        phon_convolver_default_cfg(&def);
        cfg = &def;
    } else if (!validate_cfg(cfg)) {
        return PHON_CONV_ERR_ARG;
    }

    memset(st, 0, sizeof(*st));
    st->sample_rate_hz = sample_rate_hz;
    st->cfg            = *cfg;
    /* ~3 ms one-pole smoother (~9 ms 95% click-free ramp, settles to 0-CPU bypass < 28 ms) */
    st->smooth_alpha   = 1.0f - (float)phon_dsp_exp(-1.0 / (0.003 * (double)sample_rate_hz));
    update_targets(st);
    st->active_cur = st->active_target;
    st->wet_cur    = st->wet_target;
    st->gain_cur   = st->gain_target;
    return 0;
}

int phon_convolver_set_fft_ops(phon_convolver_t *st, const phon_conv_fft_ops_t *ops)
{
    if (st == NULL || st->sample_rate_hz == 0u) {
        return PHON_CONV_ERR_ARG;
    }
    if (ops == NULL) {
        memset(&st->fft_ops, 0, sizeof(st->fft_ops));
    } else {
        st->fft_ops = *ops;
    }
    return 0;
}

int phon_convolver_stage_targets(const phon_convolver_cfg_t *cfg,
                                bool ir_loaded,
                                float *out_active,
                                float *out_wet,
                                float *out_gain)
{
    if (!validate_cfg(cfg) || out_active == NULL || out_wet == NULL || out_gain == NULL) {
        return PHON_CONV_ERR_ARG;
    }
    *out_active = (cfg->enabled && ir_loaded) ? 1.0f : 0.0f;
    *out_wet    = cfg->wet_mix;
    *out_gain   = phon_dsp_db2mag(cfg->gain_db);
    return 0;
}

int phon_convolver_set_cfg(phon_convolver_t *st, const phon_convolver_cfg_t *cfg)
{
    if (st == NULL || st->sample_rate_hz == 0u || !validate_cfg(cfg)) {
        return PHON_CONV_ERR_ARG;
    }
    st->cfg = *cfg;
    update_targets(st);
    return 0;
}

void phon_convolver_set_active(phon_convolver_t *st, bool active)
{
    if (st == NULL) {
        return;
    }
    st->cfg.enabled   = active;
    st->active_target = (active && st->ir_loaded != 0u) ? 1.0f : 0.0f;
}

void phon_convolver_reset(phon_convolver_t *st)
{
    if (st == NULL) {
        return;
    }
    memset(st->fdl,     0, sizeof(st->fdl));
    memset(st->prev_in, 0, sizeof(st->prev_in));
    memset(st->io_buf,  0, sizeof(st->io_buf));
    st->block_pos      = 0u;
    st->fdl_head       = 0u;
    st->active_cur     = st->active_target;
    st->primed_samples = (st->active_target > 0.0f) ? PHON_CONV_BLOCK_SIZE : 0u;
    st->wet_cur        = st->wet_target;
    st->gain_cur       = st->gain_target;
}

_Static_assert(sizeof(((phon_convolver_t *)0)->fdl[0]) >= (PHON_CONV_MAX_TAPS * sizeof(float)),
               "fdl[ch] must be large enough to alias PHON_CONV_MAX_TAPS float IR scratch");
_Static_assert(_Alignof(phon_conv_spec_t) >= _Alignof(float),
               "phon_conv_spec_t alignment must satisfy float* aliasing");

/* Note: ir_l and ir_r may safely alias (float *)st->fdl[0] and (float *)st->fdl[1];
 * all IR partitions are computed into st->ir_spec FIRST, and st->fdl is only zeroed
 * strictly AFTER the partition loop completes. */
int phon_convolver_load_ir_f32(phon_convolver_t *st,
                              const float *ir_l,
                              const float *ir_r,
                              uint16_t num_taps)
{
    if (st == NULL || st->sample_rate_hz == 0u || ir_l == NULL ||
        num_taps == 0u || num_taps > PHON_CONV_MAX_TAPS) {
        return PHON_CONV_ERR_ARG;
    }

    const uint8_t parts = (uint8_t)((num_taps + (PHON_CONV_BLOCK_SIZE - 1u)) / PHON_CONV_BLOCK_SIZE);
    memset(st->ir_spec, 0, sizeof(st->ir_spec));

    for (uint8_t p = 0u; p < parts; p++) {
        const uint32_t offset = (uint32_t)p * PHON_CONV_BLOCK_SIZE;
        const uint32_t rem    = (offset < num_taps) ? ((uint32_t)num_taps - offset) : 0u;
        const uint32_t take   = (rem > PHON_CONV_BLOCK_SIZE) ? PHON_CONV_BLOCK_SIZE : rem;

        /* Left channel partition */
        memset(st->fft_work, 0, sizeof(st->fft_work));
        for (uint32_t i = 0u; i < take; i++) {
            st->fft_work[i] = phon_dsp_isfinite_f32(ir_l[offset + i]) ? ir_l[offset + i] : 0.0f;
        }
        run_rfft512(st);
        pack_spec_q15(st->fft_work, &st->ir_spec[0][p]);

        /* Right channel partition (or mono->stereo promotion when ir_r == NULL) */
        if (ir_r == NULL) {
            st->ir_spec[1][p] = st->ir_spec[0][p];
        } else {
            memset(st->fft_work, 0, sizeof(st->fft_work));
            for (uint32_t i = 0u; i < take; i++) {
                st->fft_work[i] = phon_dsp_isfinite_f32(ir_r[offset + i]) ? ir_r[offset + i] : 0.0f;
            }
            run_rfft512(st);
            pack_spec_q15(st->fft_work, &st->ir_spec[1][p]);
        }
    }

    st->ir_taps        = num_taps;
    st->num_partitions = parts;
    st->ir_channels    = (ir_r == NULL) ? 1u : 2u;
    st->ir_loaded      = 1u;

    /* Reset delay line, hold dry unity during 256-sample prime, then ramp smoothly */
    memset(st->fdl,     0, sizeof(st->fdl));
    memset(st->prev_in, 0, sizeof(st->prev_in));
    memset(st->io_buf,  0, sizeof(st->io_buf));
    st->block_pos      = 0u;
    st->primed_samples = 0u;
    st->fdl_head       = 0u;
    update_targets(st);
    st->active_cur = 0.0f;
    st->wet_cur    = st->wet_target;
    st->gain_cur   = st->gain_target;
    return 0;
}

void phon_convolver_clear_ir(phon_convolver_t *st)
{
    if (st == NULL) {
        return;
    }
    memset(st->ir_spec, 0, sizeof(st->ir_spec));
    st->ir_taps        = 0u;
    st->primed_samples = 0u;
    st->num_partitions = 0u;
    st->ir_channels    = 0u;
    st->ir_loaded      = 0u;
    update_targets(st);
}

bool phon_convolver_is_loaded(const phon_convolver_t *st)
{
    return (st != NULL) && (st->ir_loaded != 0u);
}

uint16_t phon_convolver_get_ir_taps(const phon_convolver_t *st)
{
    return (st != NULL) ? st->ir_taps : 0u;
}

uint8_t phon_convolver_get_ir_channels(const phon_convolver_t *st)
{
    return (st != NULL) ? st->ir_channels : 0u;
}

int phon_convolver_process_f32(phon_convolver_t *st,
                              float *pcm_l,
                              float *pcm_r,
                              uint32_t frames)
{
    if (st == NULL || st->sample_rate_hz == 0u) {
        return PHON_CONV_ERR_ARG;
    }
    if (frames == 0u) {
        return 0;
    }
    if (pcm_l == NULL && pcm_r == NULL) {
        return PHON_CONV_ERR_ARG;
    }

    /* Fast zero-CPU bypass once disabled/unloaded and ramp settled (<-80 dB) */
    if (st->active_target == 0.0f && st->active_cur <= 1.0e-4f) {
        st->active_cur = 0.0f;
        return 0;
    }

    const float alpha = st->smooth_alpha;
    const float a_tgt = st->active_target;
    const float w_tgt = st->wet_target;
    const float g_tgt = st->gain_target;
    float a_cur     = st->active_cur;
    float w_cur     = st->wet_cur;
    float g_cur     = st->gain_cur;
    uint16_t pos    = st->block_pos;
    uint16_t primed = st->primed_samples;

    for (uint32_t n = 0u; n < frames; n++) {
        w_cur += alpha * (w_tgt - w_cur);
        g_cur += alpha * (g_tgt - g_cur);
        if (primed < PHON_CONV_BLOCK_SIZE) {
            /* Hold a_cur = 0 (100% unity dry) until first UPOLS block fills prev_in/io_buf */
            a_cur = 0.0f;
            primed++;
        } else {
            a_cur += alpha * (a_tgt - a_cur);
        }

        const float dry_l = (pcm_l != NULL) ? pcm_l[n] : 0.0f;
        const float dry_r = (pcm_r != NULL) ? pcm_r[n] : dry_l;

        /* Phase-aligned dry (prev_in[ch][pos]) + wet output (io_buf[ch][pos]) */
        const float wet_l   = st->io_buf[0][pos] * g_cur;
        const float wet_r   = st->io_buf[1][pos] * g_cur;
        const float align_l = st->prev_in[0][pos];
        const float align_r = st->prev_in[1][pos];

        /* Overwrite consumed slot with new dry sample */
        st->io_buf[0][pos] = dry_l;
        st->io_buf[1][pos] = dry_r;

        const float mix_l = align_l + (w_cur * (wet_l - align_l));
        const float mix_r = align_r + (w_cur * (wet_r - align_r));

        const float out_l = dry_l + (a_cur * (mix_l - dry_l));
        const float out_r = dry_r + (a_cur * (mix_r - dry_r));

        if (pcm_l != NULL) { pcm_l[n] = out_l; }
        if (pcm_r != NULL) { pcm_r[n] = out_r; }

        pos++;
        if (pos == PHON_CONV_BLOCK_SIZE) {
            st->block_pos = 0u;
            if (st->ir_loaded != 0u && st->num_partitions > 0u) {
                process_upols_block(st);
            } else {
                memset(st->io_buf, 0, sizeof(st->io_buf));
            }
            pos = 0u;
        }
    }

    if (a_tgt == 0.0f && a_cur <= 1.0e-4f) {
        a_cur = 0.0f;
    }
    st->block_pos      = pos;
    st->primed_samples = primed;
    st->active_cur     = phon_dsp_flush_subnormal_f32(a_cur);
    st->wet_cur    = phon_dsp_flush_subnormal_f32(w_cur);
    st->gain_cur   = phon_dsp_flush_subnormal_f32(g_cur);
    return 0;
}
