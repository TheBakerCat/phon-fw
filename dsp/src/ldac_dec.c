#include "s40/dsp/ldac_dec.h"
#include "dsp_math.h"
#include <string.h>

typedef struct { const uint8_t *buf; size_t total_bits; size_t pos; } ldac_br_t;
static const uint32_t k_rates[4] = { 44100u, 48000u, 88200u, 96000u };
static const uint8_t k_nqus[17] = { 0,4,8,10,12,14,16,18,20,22,24,25,26,28,30,32,34 };
static const uint8_t k_wl[16] = { 0,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16 };
static const uint8_t k_2d[8] = { 0,1,2,4,6,8,9,10 };
static const int32_t k_iqf[16] = { -2147483647 - 1,1431655765,613566757,286331153,138547332,68174084,33818640,16843009,8405024,4198404,2098177,1048832,524352,262160,131076,65537 };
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

static uint16_t qu_nsps(uint32_t q) { return (q < 8u) ? 2u : ((q < 20u) ? 4u : ((q < 24u) ? 8u : 16u)); }
static int32_t r_i32(double x) { return (x >= 0.0) ? (int32_t)(x + 0.5) : (int32_t)(x - 0.5); }
static int32_t clip24(int64_t v) { return (v < -8388608) ? -8388608 : ((v > 8388607) ? 8388607 : (int32_t)v); }
static int32_t s_ext(uint32_t u, uint32_t w) { return (int32_t)(u << (32u - w)) >> (32u - w); }

static int br_read(ldac_br_t *br, uint32_t w, uint32_t *out) {
    if ((w < 1u) || (w > 32u) || ((br->pos + w) > br->total_bits)) { return -1; }
    uint32_t v = 0u;
    for (uint32_t i = 0u; i < w; i++, br->pos++) { v = (v << 1) | ((uint32_t)(br->buf[br->pos >> 3] >> (7u - (br->pos & 7u))) & 1u); }
    *out = v; return 0;
}
static int huff_dec(ldac_br_t *br, const uint32_t *tbl, size_t n, uint32_t *sym) {
    uint32_t bits = 0u, b = 0u; size_t idx = 0u;
    for (uint32_t len = 1u; idx < n; len++) {
        if (br_read(br, 1u, &b)) { return -1; }
        bits = (bits << 1) | b;
        while ((idx < n) && ((tbl[idx] >> 16) < len)) { idx++; }
        for (; (idx < n) && ((tbl[idx] >> 16) == len); idx++) {
            if (((tbl[idx] >> 8) & 0xFFu) == bits) { *sym = tbl[idx] & 0xFFu; return 0; }
        }
    }
    return -1;
}

static void imdct_ola(const int32_t *spec, int32_t *ov, int32_t *pcm, uint16_t n, uint32_t stride)
{
    const uint16_t m = n / 2u, logm = (m == 64u) ? 6u : 7u;
    int32_t cos_t[128], sin_t[128], win[256], c[256];
    double re[128], im[128];
    for (uint16_t k = 0u; k < m; k++) {
        double sv = 0.0, cv = 0.0;
        s40_dsp_sin_cos((2.0 * S40_DSP_PI_D * ((double)k + 0.125)) / (2.0 * (double)n), &sv, &cv);
        cos_t[k] = r_i32(cv * 1073741824.0); sin_t[k] = r_i32(sv * 1073741824.0);
        re[k] = (double)(((int64_t)spec[n - 1u - 2u * k] * cos_t[k] - (int64_t)spec[2u * k] * sin_t[k]) >> 30);
        im[k] = (double)(((int64_t)spec[n - 1u - 2u * k] * sin_t[k] + (int64_t)spec[2u * k] * cos_t[k]) >> 30);
    }
    for (uint16_t i = 0u; i < m; i++) {
        uint16_t rev = 0u;
        for (uint16_t b = 0u; b < logm; b++) { rev = (uint16_t)((rev << 1) | ((i >> b) & 1u)); }
        if (i < rev) { double tr = re[i], ti = im[i]; re[i] = re[rev]; im[i] = im[rev]; re[rev] = tr; im[rev] = ti; }
    }
    for (uint16_t len = 2u; len <= m; len <<= 1) {
        const double ang = (2.0 * S40_DSP_PI_D) / (double)len;
        for (uint16_t i = 0u; i < m; i = (uint16_t)(i + len)) {
            for (uint16_t j = 0u; j < (len >> 1); j++) {
                double wr = 0.0, wi = 0.0;
                s40_dsp_sin_cos(ang * (double)j, &wi, &wr);
                uint16_t a = i + j, b = (uint16_t)(a + (len >> 1));
                double tr = re[b] * wr - im[b] * wi, ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr; im[b] = im[a] - ti; re[a] += tr; im[a] += ti;
            }
        }
    }
    for (uint16_t k = 0u; k < m; k++) {
        int64_t rr = (int64_t)((re[k] >= 0.0) ? (re[k] + 0.5) : (re[k] - 0.5)) >> 5;
        int64_t ii = (int64_t)((im[k] >= 0.0) ? (im[k] + 0.5) : (im[k] - 0.5)) >> 5;
        c[2u * k] = (int32_t)((rr * cos_t[k] - ii * sin_t[k]) >> 33);
        c[n - 1u - 2u * k] = (int32_t)(-((ii * cos_t[k] + rr * sin_t[k]) >> 33));
    }
    for (uint16_t i = 0u; i < n; i++) {
        double sv = 0.0; s40_dsp_sin_cos((S40_DSP_PI_D * ((double)i + 0.5)) / (2.0 * (double)n), &sv, NULL);
        double ha0 = sv * sv, ha1 = 1.0 - ha0;
        win[i] = r_i32((ha0 / ((ha0 * ha0) + (ha1 * ha1))) * 1073741824.0);
    }
    for (uint16_t k = 0u; k < m; k++) {
        pcm[k * stride] = clip24(((int64_t)ov[k] * win[n - 1u - k] - (int64_t)c[m - 1u - k] * win[k]) >> 30);
        pcm[(m + k) * stride] = clip24(((int64_t)ov[m - 1u - k] * win[m - 1u - k] + (int64_t)c[k] * win[m + k]) >> 30);
    }
    memcpy(ov, c + m, m * sizeof(int32_t));
}

static int unpack_sf(ldac_br_t *br, uint32_t ch, uint32_t nqus, int32_t idsf[34], const int32_t ch0[34])
{
    static const uint8_t s0o[4] = { 0,8,24,56 }, s0n[4] = { 8,16,32,64 }, s1o[4] = { 0,3,10,25 }, s1n[4] = { 3,7,15,32 };
    uint32_t mode = 0u, bl = 0u, off = 0u, wi = 0u, u = 0u;
    if (br_read(br, 1u, &mode) || br_read(br, 2u, &bl)) { return -1; }
    if (mode == 0u) {
        uint32_t bitlen = bl + 3u;
        if (br_read(br, 5u, &off) || br_read(br, 3u, &wi) || br_read(br, bitlen, &u)) { return -1; }
        int32_t val = (int32_t)(off + u); idsf[0] = val - (int32_t)k_sfcwgt[wi][0];
        for (uint32_t q = 1u; q < nqus; q++) {
            if (huff_dec(br, k_sf0_huff + s0o[bl], s0n[bl], &u)) { return -1; }
            val += (int32_t)u; if (val > (int32_t)(off + (1u << bitlen) - 1u)) { val -= (int32_t)(1u << bitlen); }
            idsf[q] = val - (int32_t)k_sfcwgt[wi][q];
        }
    } else if ((ch == 0u) && ((bl + 2u) > 4u)) {
        for (uint32_t q = 0u; q < nqus; q++) { if (br_read(br, 5u, &u)) { return -1; } idsf[q] = (int32_t)u; }
    } else if (ch == 0u) {
        if (br_read(br, 5u, &off) || br_read(br, 3u, &wi)) { return -1; }
        for (uint32_t q = 0u; q < nqus; q++) { if (br_read(br, bl + 2u, &u)) { return -1; } idsf[q] = (int32_t)(off + u) - k_sfcwgt[wi][q]; }
    } else {
        for (uint32_t q = 0u; q < nqus; q++) {
            if (huff_dec(br, k_sf1_huff + s1o[bl], s1n[bl], &u)) { return -1; }
            idsf[q] = (ch0[q] + s_ext(u, bl + 2u)) & 31;
        }
    }
    for (uint32_t q = 0u; q < nqus; q++) { if ((idsf[q] < 0) || (idsf[q] > 31)) { return -1; } }
    return 0;
}

static int unpack_ch(ldac_br_t *br, uint32_t ch, uint32_t nqus, uint32_t gm, uint32_t nadj,
                     const int32_t grad[34], int32_t ch0[34], int32_t spec[256])
{
    int32_t idsf[34], w1[34], w2[34], qspec[256] = {0}, rspec[256] = {0}, addwl[34] = {0}; uint32_t u = 0u;
    if (unpack_sf(br, ch, nqus, idsf, ch0)) { return -1; }
    if (ch == 0u) { memcpy(ch0, idsf, 34u * sizeof(int32_t)); }
    for (uint32_t q = 1u; gm && (q < nqus); q++) {
        int32_t d = idsf[q] - idsf[q - 1u], ad = (d < 0) ? -d : d;
        addwl[(d > 0) ? q : (q - 1u)] += (ad > 5) ? 5 : ((ad >= 2) ? (ad - 1) : 0);
    }
    for (uint32_t q = 0u; q < nqus; q++) {
        int32_t s = idsf[q] + grad[q] + (gm ? addwl[q] : 0);
        int32_t t = (s <= 0) ? s : ((gm == 1u) ? (s >> 1) : ((gm == 2u) ? ((s * 3) >> 3) : ((gm == 3u) ? (s >> 2) : s)));
        t = ((t < 1) ? 1 : t) + ((q < nadj) ? 1 : 0);
        w1[q] = (t > 15) ? 15 : t; w2[q] = (t > 15) ? (((t - 15) > 15) ? 15 : (t - 15)) : 0;
    }
    for (uint32_t q = 0u, pos = 0u; q < nqus; pos += qu_nsps(q), q++) {
        uint16_t ns = qu_nsps(q);
        if ((w1[q] == 1) && (ns == 2u)) {
            if (br_read(br, 3u, &u)) { return -1; }
            qspec[pos] = (int32_t)(k_2d[u] >> 2) - 1; qspec[pos + 1u] = (int32_t)(k_2d[u] & 3u) - 1;
        } else if (w1[q] == 1) {
            for (uint16_t k = 0u; k < ns; k += 4u) {
                if (br_read(br, 7u, &u) || (u > 80u)) { return -1; }
                qspec[pos + k] = (int32_t)((u / 27u) % 3u) - 1; qspec[pos + k + 1u] = (int32_t)((u / 9u) % 3u) - 1;
                qspec[pos + k + 2u] = (int32_t)((u / 3u) % 3u) - 1; qspec[pos + k + 3u] = (int32_t)(u % 3u) - 1;
            }
        } else {
            for (uint16_t k = 0u; (w1[q] > 1) && (k < ns); k++) {
                if (br_read(br, k_wl[w1[q]], &u)) { return -1; } qspec[pos + k] = s_ext(u, k_wl[w1[q]]);
            }
        }
    }
    for (uint32_t q = 0u, pos = 0u; q < nqus; pos += qu_nsps(q), q++) {
        for (uint16_t k = 0u; (w2[q] > 0) && (k < qu_nsps(q)); k++) {
            if (br_read(br, k_wl[w2[q]], &u)) { return -1; } rspec[pos + k] = s_ext(u, k_wl[w2[q]]);
        }
    }
    memset(spec, 0, 256u * sizeof(int32_t));
    for (uint32_t q = 0u, pos = 0u; q < nqus; pos += qu_nsps(q), q++) {
        int32_t sh1 = 31 - idsf[q], sh2 = 62 - idsf[q];
        for (uint16_t k = 0u; k < qu_nsps(q); k++) {
            int64_t p1 = (int64_t)qspec[pos + k] * k_iqf[w1[q]], v = (sh1 >= 0) ? (p1 >> sh1) : (p1 << (-sh1));
            if (w2[q] > 0) {
                int64_t p2 = (int64_t)(int32_t)((uint32_t)rspec[pos + k] * (uint32_t)k_iqf[w2[q]]) * 32769LL;
                v += (sh2 >= 0) ? (p2 >> sh2) : (p2 << (-sh2));
            }
            spec[pos + k] = (v < -2147483648LL) ? (-2147483647 - 1) : ((v > 2147483647LL) ? 2147483647 : (int32_t)v);
        }
    }
    return 0;
}

static int unpack_block(ldac_br_t *br, const s40_ldac_header_t *hdr, uint32_t chans, int32_t spec_out[2][256])
{
    uint32_t b_raw = 0u, ef = 0u, em = 0u, el = 0u, gm = 0u, ql = 0u, qh = 26u, ol = 0u, oh = 31u, nadj = 0u, u = 0u;
    if (br_read(br, 4u, &b_raw) || br_read(br, 1u, &ef)) { return -1; }
    uint32_t bands = b_raw + 2u;
    if ((bands >= 17u) || (bands > ((hdr->sample_rate_hz <= 48000u) ? 12u : 16u))) { return -1; }
    if (ef && br_read(br, 2u, &em)) { return -1; }
    for (uint32_t c = 0u; ef && (em == 3u) && (c < chans); c++) {
        if (br_read(br, 7u, &el)) { return -1; }
        for (; el > 0u; el -= (el > 32u) ? 32u : el) { if (br_read(br, (el > 32u) ? 32u : el, &u)) { return -1; } }
    }
    if (br_read(br, 2u, &gm)) { return -1; }
    if (gm == 0u) {
        if (br_read(br, 6u, &ql) || br_read(br, 6u, &qh) || br_read(br, 5u, &ol) || br_read(br, 5u, &oh) ||
            (ql > 49u) || (++qh > 50u) || (qh < ql)) { return -1; }
    } else if (br_read(br, 5u, &ql) || br_read(br, 5u, &ol) || (ql > 26u)) { return -1; }
    uint32_t nqus = k_nqus[bands];
    if (br_read(br, 5u, &nadj) || (nadj > nqus)) { return -1; }
    int32_t grad[34], ch0[34] = {0};
    for (uint32_t q = 0u; q < nqus; q++) { grad[q] = (q < qh) ? -(int32_t)ol : -(int32_t)oh; }
    if (qh > ql) {
        uint32_t row = qh - ql - 1u, ro = ((row + 1u) >> 1) * ((row >> 1) + 1u), end = (qh < nqus) ? qh : nqus;
        int32_t it = (int32_t)oh - (int32_t)ol;
        for (uint32_t q = ql; q < end; q++) {
            uint32_t col = q - ql, idx = ro + ((col <= (row >> 1)) ? col : (row - col));
            uint8_t b = (uint8_t)((k_grad_p[idx >> 2] >> ((idx & 3u) * 8u)) & 0xFFu);
            int32_t g = (col <= (row >> 1)) ? (int32_t)b : (256 - (int32_t)b);
            grad[q] += (it > 0) ? (-1 - ((g * (it - 1)) >> 8)) : ((it < 0) ? (1 + ((g * (-1 - it)) >> 8)) : 0);
        }
    }
    for (uint32_t c = 0u; c < chans; c++) { if (unpack_ch(br, c, nqus, gm, nadj, grad, ch0, spec_out[c])) { return -1; } }
    uint32_t pad = (uint32_t)((8u - (br->pos & 7u)) & 7u);
    return pad ? br_read(br, pad, &u) : 0;
}

void s40_ldac_dec_init(s40_ldac_dec_t *dec) { if (dec != NULL) { memset(dec, 0, sizeof(*dec)); } }
int s40_ldac_parse_header(const uint8_t *frame, size_t len, s40_ldac_header_t *out) {
    if (!frame || !out || (len < 3u) || (frame[0] != S40_LDAC_SYNCWORD)) { return -1; }
    uint32_t r = (frame[1] >> 5) & 7u, ch = (frame[1] >> 3) & 3u;
    uint16_t plen = (uint16_t)(((((uint16_t)(frame[1] & 7u)) << 6) | (frame[2] >> 2)) + 1u);
    if ((r >= 4u) || (ch >= 3u) || ((size_t)plen + 3u > len)) { return -1; }
    out->sample_rate_hz = k_rates[r]; out->ch_mode = (s40_ldac_ch_mode_t)ch; out->payload_bytes = plen;
    out->samples_per_channel = (out->sample_rate_hz <= 48000u) ? 128u : 256u; out->status = frame[2] & 3u;
    return 0;
}
int s40_ldac_dec_frame(s40_ldac_dec_t *dec, const uint8_t *frame, size_t frame_bytes,
                       int32_t *out_pcm_q23, size_t max_frames, s40_ldac_header_t *out_hdr) {
    s40_ldac_header_t hdr;
    if (!dec || !out_pcm_q23 || s40_ldac_parse_header(frame, frame_bytes, &hdr) ||
        (frame_bytes != (size_t)hdr.payload_bytes + 3u) || (max_frames < hdr.samples_per_channel)) { return -1; }
    if (!dec->initialized || (dec->last_sample_rate_hz != hdr.sample_rate_hz) || (dec->last_ch_mode != hdr.ch_mode)) {
        memset(dec->overlap, 0, sizeof(dec->overlap));
        dec->last_sample_rate_hz = hdr.sample_rate_hz; dec->last_ch_mode = hdr.ch_mode; dec->initialized = 1u;
    }
    ldac_br_t br = { frame + 3, (size_t)hdr.payload_bytes * 8u, 0u };
    int32_t spec[2][256]; uint32_t out_chs = (hdr.ch_mode == S40_LDAC_CH_MONO) ? 1u : 2u;
    if (hdr.ch_mode == S40_LDAC_CH_DUAL) {
        int32_t s1[2][256];
        if (unpack_block(&br, &hdr, 1u, spec) || unpack_block(&br, &hdr, 1u, s1)) { return -1; }
        memcpy(spec[1], s1[0], sizeof(spec[1]));
    } else if (unpack_block(&br, &hdr, out_chs, spec)) { return -1; }
    for (uint32_t c = 0u; c < out_chs; c++) { imdct_ola(spec[c], dec->overlap[c], out_pcm_q23 + c, hdr.samples_per_channel, out_chs); }
    if (out_hdr != NULL) { *out_hdr = hdr; }
    return (int)hdr.samples_per_channel;
}
