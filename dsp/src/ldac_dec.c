#include "phon/dsp/ldac_dec.h"
#include "dsp_math.h"
#include <string.h>

typedef struct {
    const uint8_t *buf;
    size_t len_bytes;
    size_t byte_pos;
    uint32_t acc;
    uint32_t avail;
} ldac_br_t;

static const uint32_t k_rates[4] = { 44100u, 48000u, 88200u, 96000u };
static const uint8_t k_nqus[17] = { 0,4,8,10,12,14,16,18,20,22,24,25,26,28,30,32,34 };
static const uint8_t k_wl[16] = { 0,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16 };
static const uint8_t k_2d[8] = { 0,1,2,4,6,8,9,10 };
static const int8_t k_4d[81][4] = {
    {-1,-1,-1,-1},{-1,-1,-1, 0},{-1,-1,-1, 1},{-1,-1, 0,-1},{-1,-1, 0, 0},{-1,-1, 0, 1},{-1,-1, 1,-1},{-1,-1, 1, 0},{-1,-1, 1, 1},
    {-1, 0,-1,-1},{-1, 0,-1, 0},{-1, 0,-1, 1},{-1, 0, 0,-1},{-1, 0, 0, 0},{-1, 0, 0, 1},{-1, 0, 1,-1},{-1, 0, 1, 0},{-1, 0, 1, 1},
    {-1, 1,-1,-1},{-1, 1,-1, 0},{-1, 1,-1, 1},{-1, 1, 0,-1},{-1, 1, 0, 0},{-1, 1, 0, 1},{-1, 1, 1,-1},{-1, 1, 1, 0},{-1, 1, 1, 1},
    { 0,-1,-1,-1},{ 0,-1,-1, 0},{ 0,-1,-1, 1},{ 0,-1, 0,-1},{ 0,-1, 0, 0},{ 0,-1, 0, 1},{ 0,-1, 1,-1},{ 0,-1, 1, 0},{ 0,-1, 1, 1},
    { 0, 0,-1,-1},{ 0, 0,-1, 0},{ 0, 0,-1, 1},{ 0, 0, 0,-1},{ 0, 0, 0, 0},{ 0, 0, 0, 1},{ 0, 0, 1,-1},{ 0, 0, 1, 0},{ 0, 0, 1, 1},
    { 0, 1,-1,-1},{ 0, 1,-1, 0},{ 0, 1,-1, 1},{ 0, 1, 0,-1},{ 0, 1, 0, 0},{ 0, 1, 0, 1},{ 0, 1, 1,-1},{ 0, 1, 1, 0},{ 0, 1, 1, 1},
    { 1,-1,-1,-1},{ 1,-1,-1, 0},{ 1,-1,-1, 1},{ 1,-1, 0,-1},{ 1,-1, 0, 0},{ 1,-1, 0, 1},{ 1,-1, 1,-1},{ 1,-1, 1, 0},{ 1,-1, 1, 1},
    { 1, 0,-1,-1},{ 1, 0,-1, 0},{ 1, 0,-1, 1},{ 1, 0, 0,-1},{ 1, 0, 0, 0},{ 1, 0, 0, 1},{ 1, 0, 1,-1},{ 1, 0, 1, 0},{ 1, 0, 1, 1},
    { 1, 1,-1,-1},{ 1, 1,-1, 0},{ 1, 1,-1, 1},{ 1, 1, 0,-1},{ 1, 1, 0, 0},{ 1, 1, 0, 1},{ 1, 1, 1,-1},{ 1, 1, 1, 0},{ 1, 1, 1, 1}
};
static const float k_iqf_f[16] = {
    0.0f, 1431655765.0f, 613566757.0f, 286331153.0f,
    138547332.0f, 68174084.0f, 33818640.0f, 16843009.0f,
    8405024.0f, 4198404.0f, 2098177.0f, 1048832.0f,
    524352.0f, 262160.0f, 131076.0f, 65537.0f
};
static const float k_pow2_m39[32] = {
    0x1.0p-39f, 0x1.0p-38f, 0x1.0p-37f, 0x1.0p-36f,
    0x1.0p-35f, 0x1.0p-34f, 0x1.0p-33f, 0x1.0p-32f,
    0x1.0p-31f, 0x1.0p-30f, 0x1.0p-29f, 0x1.0p-28f,
    0x1.0p-27f, 0x1.0p-26f, 0x1.0p-25f, 0x1.0p-24f,
    0x1.0p-23f, 0x1.0p-22f, 0x1.0p-21f, 0x1.0p-20f,
    0x1.0p-19f, 0x1.0p-18f, 0x1.0p-17f, 0x1.0p-16f,
    0x1.0p-15f, 0x1.0p-14f, 0x1.0p-13f, 0x1.0p-12f,
    0x1.0p-11f, 0x1.0p-10f, 0x1.0p-9f,  0x1.0p-8f
};
static const uint32_t k_grad_p[163] = {
    0x80111F80u,0x2B0A450Cu,0x571F0980u,0x803E1808u,0x612F1308u,0x4B251107u,0x1F0F0780u,0x0D07673Bu,0x8053301Au,0x29170C06u,0x0B066B45u,0x5A3A2314u,0x120B0680u,0x6E4C311Fu,0x1B110A06u,0x805F422Bu,0x180F0A06u,0x70523926u,0x160E0906u,0x62483222u,0x0D090680u,0x3F2D1F14u,0x09067257u,0x281C130Du,0x80654D38u,0x120C0806u,0x4533241Au,0x0806735Bu,0x2118110Cu,0x68513E2Eu,
    0x0B080680u,0x2A1F1610u,0x745E4A38u,0x0F0B0805u,0x33261C15u,0x806A5543u,0x0E0A0805u,0x2F231A13u,0x75614E3Du,0x0E0A0705u,0x2B211912u,0x6C584738u,0x0A070580u,0x1F17110Du,0x51413328u,0x07057663u,0x16110D09u,0x3C2F251Du,0x806D5B4Bu,0x0C090705u,0x231B1510u,0x5445372Cu,0x07057765u,0x140F0C09u,0x33292019u,0x6E5E4E40u,0x09070580u,0x18130F0Bu,0x3B30261Fu,0x77675748u,
    0x0B090705u,0x1D17120Eu,0x43372D24u,0x80706051u,0x0B080705u,0x1B16110Eu,0x3F342A22u,0x7868594Bu,0x0B080705u,0x1A15110Du,0x3B302820u,0x71625346u,0x08070580u,0x14100D0Au,0x2E251F19u,0x5B4E4237u,0x0605786Au,0x0F0C0A08u,0x231D1813u,0x493E342Bu,0x80716356u,0x0A080605u,0x17120F0Cu,0x3129221Cu,0x5D51453Au,0x0605796Bu,0x0F0C0A08u,0x201A1612u,0x41372E27u,0x7265584Cu,
    0x08060580u,0x110E0C09u,0x251F1915u,0x483D342Cu,0x796C5F53u,0x09080605u,0x14110E0Bu,0x2A231D18u,0x4E443A31u,0x8073665Au,0x09080605u,0x13100D0Bu,0x28211C17u,0x4A40372Fu,0x7A6D6155u,0x09070605u,0x13100D0Bu,0x26201B16u,0x463D342Cu,0x74675C50u,0x07060580u,0x0F0D0B09u,0x1F1A1612u,0x3A312A24u,0x62574C42u,0x06057A6Eu,0x0C0A0907u,0x1915120Fu,0x2F28221Du,0x52483F37u,
    0x8074685Du,0x09070605u,0x110E0C0Au,0x211C1814u,0x3C342D27u,0x63594E45u,0x06057A6Fu,0x0C0A0807u,0x1714110Eu,0x2B25201Bu,0x4B423932u,0x75695F54u,0x07060580u,0x0E0C0A08u,0x1A161310u,0x3029241Fu,0x50473E37u,0x7A6F655Au,0x08070605u,0x100D0B0Au,0x1D191612u,0x342D2722u,0x564D443Cu,0x80756A60u,0x08070605u,0x0F0D0B0Au,0x1C181512u,0x322C2621u,0x52494139u,0x7B70665Cu,
    0x08070605u,0x0F0D0B09u,0x1B181411u,0x302A2420u,0x4E463E37u,0x766B6158u,0x07060580u,0x0D0B0908u,0x1714110Fu,0x28231F1Au,0x433B342Eu,0x675D544Bu,0x00007B71u
};
static const uint8_t k_sfcwgt[8][34] = {
    {1,0,0,1,1,1,2,2,2,2,2,2,3,3,3,3,3,3,3,3,3,3,3,4,4,5,5,6,6,7,7,8,8,8},{0,1,1,2,3,4,4,4,4,5,6,6,6,6,6,7,7,7,7,7,7,7,8,8,8,9,10,10,11,11,12,12,12,12},
    {0,1,1,2,3,3,3,3,3,4,4,5,5,5,5,5,5,5,5,5,5,5,6,6,6,7,8,9,9,10,10,11,11,11},{0,1,3,4,5,5,6,6,6,6,7,7,7,7,7,7,7,7,7,7,7,7,7,8,8,8,8,9,9,9,10,10,10,10},
    {0,1,3,4,5,5,6,7,7,8,8,9,9,10,10,10,10,11,11,11,11,11,11,12,12,12,12,12,12,13,13,13,13,13},{1,0,1,2,2,3,3,4,4,5,6,7,7,8,8,8,9,9,9,9,9,10,10,10,10,10,10,10,11,11,11,11,11,11},
    {0,0,1,1,2,2,2,2,2,3,3,3,3,4,4,4,4,4,4,4,4,4,4,5,5,6,7,7,7,8,9,9,9,9},{0,0,1,2,3,4,4,5,5,6,7,7,8,8,8,8,9,9,9,9,9,10,10,10,10,11,11,11,11,12,12,12,12,12}
};
static const uint32_t k_sf0_huff[120] = {
    0x020000u,0x020101u,0x020207u,0x030606u,0x040E02u,0x051E05u,0x063E03u,0x063F04u,0x020100u,0x020201u,0x02030Fu,0x040002u,0x04010Eu,0x050603u,0x05050Du,0x060F04u,0x060E0Cu,0x071305u,0x082306u,0x082407u,0x082508u,0x082209u,0x08210Au,0x08200Bu,0x020200u,0x030101u,0x030702u,0x03001Fu,0x040D03u,0x04051Eu,
    0x050C04u,0x051805u,0x05191Cu,0x05091Du,0x061B06u,0x061D1Bu,0x072107u,0x073F08u,0x073819u,0x07201Au,0x086A09u,0x086B0Au,0x08680Bu,0x08730Cu,0x08790Du,0x087C0Eu,0x087D0Fu,0x087A10u,0x087B11u,0x087812u,0x087213u,0x084414u,0x084515u,0x084716u,0x084617u,0x086918u,0x030000u,0x030101u,0x040402u,0x040503u,
    0x04063Du,0x04073Eu,0x04083Fu,0x051204u,0x051305u,0x05143Au,0x05153Bu,0x05163Cu,0x062E06u,0x062F07u,0x063008u,0x063138u,0x063239u,0x076609u,0x07670Au,0x076835u,0x076936u,0x076A37u,0x08D60Bu,0x08D70Cu,0x08D80Du,0x08D90Eu,0x08DA0Fu,0x08DB10u,0x08DC11u,0x08DD12u,0x08DE13u,0x08DF14u,0x08E015u,0x08E116u,
    0x08E217u,0x08E318u,0x08E419u,0x08E51Au,0x08E61Bu,0x08E71Cu,0x08E81Du,0x08E91Eu,0x08EA1Fu,0x08EB20u,0x08EC21u,0x08ED22u,0x08EE23u,0x08EF24u,0x08F025u,0x08F126u,0x08F227u,0x08F328u,0x08F429u,0x08F52Au,0x08F62Bu,0x08F72Cu,0x08F82Du,0x08F92Eu,0x08FA2Fu,0x08FB30u,0x08FC31u,0x08FD32u,0x08FE33u,0x08FF34u
};
static const uint32_t k_sf1_huff[57] = {
    0x010000u,0x020301u,0x020203u,0x010100u,0x020107u,0x030001u,0x040306u,0x050402u,0x060B03u,0x060A05u,0x010100u,0x030101u,0x03000Fu,0x040402u,0x04060Eu,0x050E03u,0x050F04u,0x06150Cu,0x06140Du,0x072C05u,0x072F0Bu,0x085A06u,0x085D07u,0x085C09u,0x085B0Au,0x030000u,0x030501u,0x03071Fu,0x040702u,0x040C03u,
    0x040404u,0x040205u,0x040306u,0x040507u,0x040908u,0x051009u,0x06230Au,0x061A1Eu,0x07330Bu,0x07360Cu,0x076E0Du,0x076F14u,0x076D15u,0x076C16u,0x076B17u,0x076A18u,0x076819u,0x07691Au,0x07451Bu,0x07441Cu,0x07371Du,0x08600Eu,0x08650Fu,0x086210u,0x086111u,0x086312u,0x086413u
};

PHON_DSP_ALWAYS_INLINE uint16_t qu_nsps(uint32_t q)
{
    return (q < 8u) ? 2u : ((q < 20u) ? 4u : ((q < 24u) ? 8u : 16u));
}

PHON_DSP_ALWAYS_INLINE int32_t f_to_q23(float v)
{
    if (!(v > -8388608.0f)) {
        return (v != v) ? 0 : -8388608;
    }
    if (v >= 8388607.0f) {
        return 8388607;
    }
    return (int32_t)((v >= 0.0f) ? (v + 0.5f) : (v - 0.5f));
}

PHON_DSP_ALWAYS_INLINE int32_t s_ext(uint32_t u, uint32_t w)
{
    const uint32_t m = 1u << (w - 1u);
    return (int32_t)(((u & ((m << 1) - 1u)) ^ m) - m);
}

static inline void br_init(ldac_br_t *br, const uint8_t *buf, size_t len_bytes)
{
    br->buf = buf;
    br->len_bytes = len_bytes;
    br->byte_pos = 0u;
    br->acc = 0u;
    br->avail = 0u;
}

PHON_DSP_ALWAYS_INLINE void br_refill(ldac_br_t *br)
{
    while (br->avail <= 24u && br->byte_pos < br->len_bytes) {
        br->acc |= ((uint32_t)br->buf[br->byte_pos++]) << (24u - br->avail);
        br->avail += 8u;
    }
}

PHON_DSP_ALWAYS_INLINE size_t br_bits_used(const ldac_br_t *br)
{
    return (br->byte_pos * 8u) - (size_t)br->avail;
}

PHON_DSP_ALWAYS_INLINE int br_read24(ldac_br_t *br, uint32_t w, uint32_t *out)
{
    if (br->avail < w) {
        br_refill(br);
        if (br->avail < w) {
            return -1;
        }
    }
    *out = br->acc >> (32u - w);
    br->acc <<= w;
    br->avail -= w;
    return 0;
}

PHON_DSP_ALWAYS_INLINE int br_read(ldac_br_t *br, uint32_t w, uint32_t *out)
{
    if (w == 0u || w > 32u) {
        return -1;
    }
    if (w <= 24u) {
        return br_read24(br, w, out);
    }
    uint32_t hi = 0u, lo = 0u;
    if (br_read24(br, w - 16u, &hi) || br_read24(br, 16u, &lo)) {
        return -1;
    }
    *out = (hi << 16) | lo;
    return 0;
}

static int huff_dec(ldac_br_t *br, const uint32_t *tbl, size_t n, uint32_t *sym)
{
    if (br->avail < 8u) {
        br_refill(br);
    }
    size_t idx = 0u;
    for (uint32_t len = 1u; idx < n; len++) {
        if (len > br->avail) {
            br_refill(br);
            if (len > br->avail) {
                return -1;
            }
        }
        const uint32_t bits = br->acc >> (32u - len);
        while ((idx < n) && ((tbl[idx] >> 16) < len)) {
            idx++;
        }
        for (; (idx < n) && ((tbl[idx] >> 16) == len); idx++) {
            if (((tbl[idx] >> 8) & 0xFFu) == bits) {
                br->acc <<= len;
                br->avail -= len;
                *sym = tbl[idx] & 0xFFu;
                return 0;
            }
        }
    }
    return -1;
}

/* Precompute IMDCT/FFT twiddles, TDAC window, and bit-reversal LUT once per frame size n.
 * Keep noinline so cold one-time double setup stays out of the per-frame audio hot path. */
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
static void ensure_imdct_tables(phon_ldac_dec_t *dec, uint16_t n)
{
    if (dec->cached_n == n) {
        return;
    }
    const uint16_t m = n / 2u;
    const uint16_t half_m = m / 2u;
    const uint16_t logm = (m == 64u) ? 6u : 7u;
    for (uint16_t k = 0u; k < m; k++) {
        double sv = 0.0, cv = 0.0;
        phon_dsp_sin_cos((2.0 * PHON_DSP_PI_D * ((double)k + 0.125)) / (2.0 * (double)n), &sv, &cv);
        dec->cos_t[k] = (float)cv;
        dec->sin_t[k] = (float)sv;
        uint8_t rev = 0u;
        for (uint16_t b = 0u; b < logm; b++) {
            rev = (uint8_t)((rev << 1) | ((k >> b) & 1u));
        }
        dec->bitrev[k] = rev;
    }
    for (uint16_t k = 0u; k < half_m; k++) {
        double sv = 0.0, cv = 0.0;
        phon_dsp_sin_cos((2.0 * PHON_DSP_PI_D * (double)k) / (double)m, &sv, &cv);
        dec->fft_wr[k] = (float)cv;
        dec->fft_wi[k] = (float)sv;
    }
    for (uint16_t i = 0u; i < n; i++) {
        double sv = 0.0;
        phon_dsp_sin_cos((PHON_DSP_PI_D * ((double)i + 0.5)) / (2.0 * (double)n), &sv, NULL);
        const double ha0 = sv * sv;
        const double ha1 = 1.0 - ha0;
        dec->win[i] = (float)(ha0 / ((ha0 * ha0) + (ha1 * ha1)));
    }
    dec->cached_n = n;
}

static void imdct_ola(phon_ldac_dec_t *dec, const float *spec, float *ov,
                      int32_t *pcm, uint16_t n, uint32_t stride)
{
    ensure_imdct_tables(dec, n);

    const uint16_t m = n / 2u;
    const float *cos_t = dec->cos_t;
    const float *sin_t = dec->sin_t;
    const float *win = dec->win;
    const uint8_t *bitrev = dec->bitrev;
    float *re = dec->sc.imdct.re;
    float *im = dec->sc.imdct.im;
    float *c = dec->sc.imdct.c;

    for (uint16_t k = 0u; k < m; k++) {
        const uint8_t r = bitrev[k];
        const float s_odd = spec[n - 1u - (2u * k)];
        const float s_even = spec[2u * k];
        const float ck = cos_t[k];
        const float sk = sin_t[k];
        re[r] = (s_odd * ck) - (s_even * sk);
        im[r] = (s_odd * sk) + (s_even * ck);
    }

    /* Hoisted Stage 1 (len=2, wr=1, wi=0): zero multiplies */
    for (uint16_t i = 0u; i < m; i = (uint16_t)(i + 2u)) {
        const float r0 = re[i], r1 = re[i + 1u];
        const float i0 = im[i], i1 = im[i + 1u];
        re[i] = r0 + r1;
        im[i] = i0 + i1;
        re[i + 1u] = r0 - r1;
        im[i + 1u] = i0 - i1;
    }

    /* Hoisted Stage 2 (len=4, j=0:(1,0), j=1:(0,+1)): zero multiplies */
    for (uint16_t i = 0u; i < m; i = (uint16_t)(i + 4u)) {
        const float ra0 = re[i], ia0 = im[i];
        const float rb0 = re[i + 2u], ib0 = im[i + 2u];
        re[i]      = ra0 + rb0;
        im[i]      = ia0 + ib0;
        re[i + 2u] = ra0 - rb0;
        im[i + 2u] = ia0 - ib0;

        const float ra1 = re[i + 1u], ia1 = im[i + 1u];
        const float rb1 = re[i + 3u], ib1 = im[i + 3u];
        re[i + 1u] = ra1 - ib1;
        im[i + 1u] = ia1 + rb1;
        re[i + 3u] = ra1 + ib1;
        im[i + 3u] = ia1 - rb1;
    }

    for (uint16_t len = 8u; len <= m; len <<= 1) {
        const uint16_t half = len >> 1;
        const uint16_t tw_stride = (uint16_t)(m / len);
        for (uint16_t i = 0u; i < m; i = (uint16_t)(i + len)) {
            float *ra = re + i;
            float *ia = im + i;
            float *rb = ra + half;
            float *ib = ia + half;
            uint16_t tw = 0u;
            for (uint16_t j = 0u; j < half; j++, tw = (uint16_t)(tw + tw_stride)) {
                const float wr = dec->fft_wr[tw];
                const float wi = dec->fft_wi[tw];
                const float rbj = rb[j];
                const float ibj = ib[j];
                const float tr = (rbj * wr) - (ibj * wi);
                const float ti = (rbj * wi) + (ibj * wr);
                rb[j] = ra[j] - tr;
                ib[j] = ia[j] - ti;
                ra[j] += tr;
                ia[j] += ti;
            }
        }
    }

    for (uint16_t k = 0u; k < m; k++) {
        const float rk = re[k];
        const float ik = im[k];
        const float ck = cos_t[k];
        const float sk = sin_t[k];
        c[2u * k] = (rk * ck) - (ik * sk);
        c[n - 1u - (2u * k)] = -((ik * ck) + (rk * sk));
    }

    for (uint16_t k = 0u; k < m; k++) {
        pcm[k * stride] = f_to_q23((ov[k] * win[n - 1u - k]) - (c[m - 1u - k] * win[k]));
        pcm[(m + k) * stride] = f_to_q23((ov[m - 1u - k] * win[m - 1u - k]) + (c[k] * win[m + k]));
    }
    memcpy(ov, c + m, (size_t)m * sizeof(float));
}

static int unpack_sf(ldac_br_t *br, uint32_t ch, uint32_t nqus, int8_t idsf[34], const int8_t ch0[34])
{
    static const uint8_t s0o[4] = { 0,8,24,56 }, s0n[4] = { 8,16,32,64 };
    static const uint8_t s1o[4] = { 0,3,10,25 }, s1n[4] = { 3,7,15,32 };
    uint32_t mode = 0u, bl = 0u, off = 0u, wi = 0u, u = 0u;
    if (br_read(br, 1u, &mode) || br_read(br, 2u, &bl)) {
        return -1;
    }
    if (mode == 0u) {
        const uint32_t bitlen = bl + 3u;
        if (br_read(br, 5u, &off) || br_read(br, 3u, &wi) || br_read(br, bitlen, &u)) {
            return -1;
        }
        int32_t val = (int32_t)(off + u);
        int32_t sf0 = val - (int32_t)k_sfcwgt[wi][0];
        if ((sf0 < 0) || (sf0 > 31)) { return -1; }
        idsf[0] = (int8_t)sf0;
        const uint32_t *sf0_tbl = k_sf0_huff + s0o[bl];
        const size_t sf0_n = s0n[bl];
        const int32_t max_val = (int32_t)(off + (1u << bitlen) - 1u);
        const int32_t wrap_sub = (int32_t)(1u << bitlen);
        const uint8_t *wgt = k_sfcwgt[wi];
        for (uint32_t q = 1u; q < nqus; q++) {
            if (huff_dec(br, sf0_tbl, sf0_n, &u)) { return -1; }
            val += (int32_t)u;
            if (val > max_val) {
                val -= wrap_sub;
            }
            int32_t sf = val - (int32_t)wgt[q];
            if ((sf < 0) || (sf > 31)) { return -1; }
            idsf[q] = (int8_t)sf;
        }
    } else if ((ch == 0u) && ((bl + 2u) > 4u)) {
        for (uint32_t q = 0u; q < nqus; q++) {
            if (br_read(br, 5u, &u)) { return -1; }
            idsf[q] = (int8_t)u;
        }
    } else if (ch == 0u) {
        if (br_read(br, 5u, &off) || br_read(br, 3u, &wi)) { return -1; }
        const uint32_t nbits = bl + 2u;
        const uint8_t *wgt = k_sfcwgt[wi];
        for (uint32_t q = 0u; q < nqus; q++) {
            if (br_read(br, nbits, &u)) { return -1; }
            int32_t sf = (int32_t)(off + u) - (int32_t)wgt[q];
            if ((sf < 0) || (sf > 31)) { return -1; }
            idsf[q] = (int8_t)sf;
        }
    } else {
        const uint32_t *sf1_tbl = k_sf1_huff + s1o[bl];
        const size_t sf1_n = s1n[bl];
        const uint32_t nbits = bl + 2u;
        for (uint32_t q = 0u; q < nqus; q++) {
            if (huff_dec(br, sf1_tbl, sf1_n, &u)) { return -1; }
            idsf[q] = (int8_t)(((int32_t)ch0[q] + s_ext(u, nbits)) & 31);
        }
    }
    return 0;
}

static int unpack_ch(phon_ldac_dec_t *dec, ldac_br_t *br, uint32_t ch, uint32_t nqus,
                     uint32_t gm, uint32_t nadj, const int8_t grad[34],
                     int8_t ch0[34], float spec[256])
{
    int8_t idsf[34] = {0}, w1[34] = {0}, w2[34] = {0}, addwl[34] = {0};
    uint32_t u = 0u;
    int16_t *qspec = dec->sc.unpack.qspec;
    int16_t *rspec = dec->sc.unpack.rspec;

    if (unpack_sf(br, ch, nqus, idsf, ch0)) {
        return -1;
    }
    if (ch == 0u) {
        memcpy(ch0, idsf, 34u);
    }
    for (uint32_t q = 1u; gm && (q < nqus); q++) {
        int32_t d = (int32_t)idsf[q] - (int32_t)idsf[q - 1u];
        int32_t ad = (d < 0) ? -d : d;
        addwl[(d > 0) ? q : (q - 1u)] =
            (int8_t)(addwl[(d > 0) ? q : (q - 1u)] + ((ad > 5) ? 5 : ((ad >= 2) ? (ad - 1) : 0)));
    }
    for (uint32_t q = 0u; q < nqus; q++) {
        int32_t s = (int32_t)idsf[q] + (int32_t)grad[q] + (gm ? (int32_t)addwl[q] : 0);
        int32_t t = (s <= 0) ? s : ((gm == 1u) ? (s >> 1) : ((gm == 2u) ? ((s * 3) >> 3) : ((gm == 3u) ? (s >> 2) : s)));
        t = ((t < 1) ? 1 : t) + ((q < nadj) ? 1 : 0);
        w1[q] = (int8_t)((t > 15) ? 15 : t);
        w2[q] = (int8_t)((t > 15) ? (((t - 15) > 15) ? 15 : (t - 15)) : 0);
    }

    uint32_t pos = 0u;
    for (uint32_t q = 0u; q < nqus; q++) {
        const uint16_t ns = qu_nsps(q);
        const int8_t wq = w1[q];
        if ((wq == 1) && (ns == 2u)) {
            if (br_read(br, 3u, &u)) { return -1; }
            qspec[pos]      = (int16_t)((int32_t)(k_2d[u] >> 2) - 1);
            qspec[pos + 1u] = (int16_t)((int32_t)(k_2d[u] & 3u) - 1);
        } else if (wq == 1) {
            for (uint16_t k = 0u; k < ns; k = (uint16_t)(k + 4u)) {
                if (br_read(br, 7u, &u) || (u > 80u)) { return -1; }
                const int8_t *row4 = k_4d[u];
                qspec[pos + k]      = row4[0];
                qspec[pos + k + 1u] = row4[1];
                qspec[pos + k + 2u] = row4[2];
                qspec[pos + k + 3u] = row4[3];
            }
        } else {
            const uint32_t wl = k_wl[(uint8_t)wq];
            for (uint16_t k = 0u; k < ns; k++) {
                if (br_read(br, wl, &u)) { return -1; }
                qspec[pos + k] = (int16_t)s_ext(u, wl);
            }
        }
        pos += ns;
    }

    const uint32_t total_bins = pos;
    pos = 0u;
    for (uint32_t q = 0u; q < nqus; q++) {
        const uint16_t ns = qu_nsps(q);
        const int8_t wr = w2[q];
        if (wr > 0) {
            const uint32_t wl = k_wl[(uint8_t)wr];
            for (uint16_t k = 0u; k < ns; k++) {
                if (br_read(br, wl, &u)) { return -1; }
                rspec[pos + k] = (int16_t)s_ext(u, wl);
            }
        }
        pos += ns;
    }

    pos = 0u;
    for (uint32_t q = 0u; q < nqus; q++) {
        const uint16_t ns = qu_nsps(q);
        const float p2 = k_pow2_m39[(uint8_t)idsf[q]];
        const float s1 = k_iqf_f[(uint8_t)w1[q]] * p2;
        if (w2[q] > 0) {
            const float s2 = k_iqf_f[(uint8_t)w2[q]] * (32769.0f / 2147483648.0f) * p2;
            for (uint16_t k = 0u; k < ns; k++) {
                spec[pos + k] = ((float)qspec[pos + k] * s1) + ((float)rspec[pos + k] * s2);
            }
        } else {
            for (uint16_t k = 0u; k < ns; k++) {
                spec[pos + k] = (float)qspec[pos + k] * s1;
            }
        }
        pos += ns;
    }
    if (total_bins < PHON_LDAC_MAX_SAMPLES) {
        memset(spec + total_bins, 0, (PHON_LDAC_MAX_SAMPLES - total_bins) * sizeof(float));
    }
    return 0;
}

static int unpack_block(phon_ldac_dec_t *dec, ldac_br_t *br, const phon_ldac_header_t *hdr,
                        uint32_t chans, float *spec0, float *spec1)
{
    uint32_t b_raw = 0u, ef = 0u, em = 0u, el = 0u, gm = 0u;
    uint32_t ql = 0u, qh = 26u, ol = 0u, oh = 31u, nadj = 0u, u = 0u;
    if (br_read(br, 4u, &b_raw) || br_read(br, 1u, &ef)) {
        return -1;
    }
    const uint32_t bands = b_raw + 2u;
    if ((bands >= 17u) || (bands > ((hdr->sample_rate_hz <= 48000u) ? 12u : 16u))) {
        return -1;
    }
    if (ef && br_read(br, 2u, &em)) {
        return -1;
    }
    for (uint32_t c = 0u; ef && (em == 3u) && (c < chans); c++) {
        if (br_read(br, 7u, &el)) { return -1; }
        for (; el > 0u; el -= (el > 32u) ? 32u : el) {
            if (br_read(br, (el > 32u) ? 32u : el, &u)) { return -1; }
        }
    }
    if (br_read(br, 2u, &gm)) {
        return -1;
    }
    if (gm == 0u) {
        if (br_read(br, 6u, &ql) || br_read(br, 6u, &qh) ||
            br_read(br, 5u, &ol) || br_read(br, 5u, &oh) ||
            (ql > 49u) || (++qh > 50u) || (qh < ql)) {
            return -1;
        }
    } else if (br_read(br, 5u, &ql) || br_read(br, 5u, &ol) || (ql > 26u)) {
        return -1;
    }
    const uint32_t nqus = k_nqus[bands];
    if (br_read(br, 5u, &nadj) || (nadj > nqus)) {
        return -1;
    }
    int8_t grad[34], ch0[34];
    memset(ch0, 0, sizeof(ch0));
    for (uint32_t q = 0u; q < nqus; q++) {
        grad[q] = (int8_t)((q < qh) ? -(int32_t)ol : -(int32_t)oh);
    }
    if (qh > ql) {
        const uint32_t row = qh - ql - 1u;
        const uint32_t ro = ((row + 1u) >> 1) * ((row >> 1) + 1u);
        const uint32_t end = (qh < nqus) ? qh : nqus;
        const int32_t it = (int32_t)oh - (int32_t)ol;
        for (uint32_t q = ql; q < end; q++) {
            const uint32_t col = q - ql;
            const uint32_t idx = ro + ((col <= (row >> 1)) ? col : (row - col));
            const uint8_t b = (uint8_t)((k_grad_p[idx >> 2] >> ((idx & 3u) * 8u)) & 0xFFu);
            const int32_t g = (col <= (row >> 1)) ? (int32_t)b : (256 - (int32_t)b);
            const int32_t delta = (it > 0) ? (-1 - ((g * (it - 1)) >> 8))
                                           : ((it < 0) ? (1 + ((g * (-1 - it)) >> 8)) : 0);
            grad[q] = (int8_t)((int32_t)grad[q] + delta);
        }
    }
    if (unpack_ch(dec, br, 0u, nqus, gm, nadj, grad, ch0, spec0)) {
        return -1;
    }
    if ((chans == 2u) && (spec1 != NULL)) {
        if (unpack_ch(dec, br, 1u, nqus, gm, nadj, grad, ch0, spec1)) {
            return -1;
        }
    }
    const uint32_t pad = (uint32_t)((8u - (br_bits_used(br) & 7u)) & 7u);
    return pad ? br_read(br, pad, &u) : 0;
}

size_t phon_ldac_dec_state_size(void)
{
    return sizeof(phon_ldac_dec_t);
}

void phon_ldac_dec_init(phon_ldac_dec_t *dec)
{
    if (dec != NULL) {
        memset(dec, 0, sizeof(*dec));
    }
}

void phon_ldac_dec_reset(phon_ldac_dec_t *dec)
{
    if (dec != NULL) {
        memset(dec->overlap, 0, sizeof(dec->overlap));
        dec->initialized = 0u;
    }
}

int phon_ldac_parse_header(const uint8_t *frame, size_t len, phon_ldac_header_t *out)
{
    if (!frame || !out || (len < 3u) || (frame[0] != PHON_LDAC_SYNCWORD)) {
        return -1;
    }
    const uint32_t r = (frame[1] >> 5) & 7u;
    const uint32_t ch = (frame[1] >> 3) & 3u;
    const uint16_t plen = (uint16_t)(((((uint16_t)(frame[1] & 7u)) << 6) | (frame[2] >> 2)) + 1u);
    const uint16_t min_plen = (ch == (uint32_t)PHON_LDAC_CH_MONO) ? 11u : 22u;
    if ((r >= 4u) || (ch >= 3u) || (plen < min_plen) || ((size_t)plen + 3u > len)) {
        return -1;
    }
    out->sample_rate_hz = k_rates[r];
    out->ch_mode = (phon_ldac_ch_mode_t)ch;
    out->payload_bytes = plen;
    out->samples_per_channel = (out->sample_rate_hz <= 48000u) ? 128u : 256u;
    out->status = frame[2] & 3u;
    return 0;
}

int phon_ldac_dec_frame(phon_ldac_dec_t *dec, const uint8_t *frame, size_t frame_bytes,
                       int32_t *out_pcm_q23, size_t max_frames, phon_ldac_header_t *out_hdr)
{
    phon_ldac_header_t hdr;
    if (!dec || !out_pcm_q23 || phon_ldac_parse_header(frame, frame_bytes, &hdr) ||
        (frame_bytes != (size_t)hdr.payload_bytes + 3u) || (max_frames < hdr.samples_per_channel)) {
        return -1;
    }
    /* Unpack spectral blocks BEFORE mutating overlap/mode so corrupt frames never wipe live state */
    ldac_br_t br;
    br_init(&br, frame + 3, (size_t)hdr.payload_bytes);
    const uint32_t out_chs = (hdr.ch_mode == PHON_LDAC_CH_MONO) ? 1u : 2u;
    if (hdr.ch_mode == PHON_LDAC_CH_DUAL) {
        if (unpack_block(dec, &br, &hdr, 1u, dec->spec[0], NULL) ||
            unpack_block(dec, &br, &hdr, 1u, dec->spec[1], NULL)) {
            return -1;
        }
    } else {
        if (unpack_block(dec, &br, &hdr, out_chs, dec->spec[0], dec->spec[1])) {
            return -1;
        }
    }
    if (!dec->initialized || (dec->last_sample_rate_hz != hdr.sample_rate_hz) ||
        (dec->last_ch_mode != hdr.ch_mode)) {
        memset(dec->overlap, 0, sizeof(dec->overlap));
        dec->last_sample_rate_hz = hdr.sample_rate_hz;
        dec->last_ch_mode = hdr.ch_mode;
        dec->initialized = 1u;
    }
    for (uint32_t c = 0u; c < out_chs; c++) {
        imdct_ola(dec, dec->spec[c], dec->overlap[c], out_pcm_q23 + c,
                  hdr.samples_per_channel, out_chs);
    }
    if (out_hdr != NULL) {
        *out_hdr = hdr;
    }
    return (int)hdr.samples_per_channel;
}
