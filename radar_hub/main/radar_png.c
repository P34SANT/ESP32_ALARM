#include "radar_png.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_timer.h"
#include "sys_rtc.h"
#include "alarm_fsm.h"

/* 320x240 4-bit indexed PNG compressed with RFC 1951 Fixed-Huffman DEFLATE (BFINAL=1, BTYPE=01).
 * Uses literal + RLE (d=1) + prev-scanline (d=161) matches -> typical ~2.5-5 KB output. */
#define ROW_BYTES    (1 + (RADAR_PNG_W / 2))
#define PNG_BUF_CAP  16384

#define RADAR_OX     160
#define RADAR_OY     212
#define RADAR_SC     0.030f /* 6000 mm -> 180 px */

enum {
    C_BG = 0,
    C_BAR,
    C_BORDER,
    C_GRID,
    C_GRID_HI,
    C_GREEN,
    C_CYAN,
    C_ZONE_FILL,
    C_AMBER,
    C_RED,
    C_GRAY,
    C_MINT,
    C_WHITE,
    C_ALM_BAR,
    C_DIV,
    C_PLOT_BG,
};

static const uint8_t s_plte[16 * 3] = {
    0x02, 0x07, 0x05, /* 0  BG */
    0x07, 0x14, 0x0E, /* 1  BAR */
    0x0C, 0x21, 0x18, /* 2  BORDER */
    0x14, 0x4D, 0x31, /* 3  GRID */
    0x1D, 0x78, 0x4B, /* 4  GRID_HI */
    0x22, 0xFF, 0x88, /* 5  GREEN */
    0x38, 0xE8, 0xFF, /* 6  CYAN */
    0x08, 0x24, 0x2A, /* 7  ZONE_FILL */
    0xFF, 0xBE, 0x3B, /* 8  AMBER */
    0xFF, 0x3B, 0x4E, /* 9  RED */
    0x6D, 0x82, 0x78, /* 10 GRAY */
    0x88, 0xCC, 0xA8, /* 11 MINT */
    0xE8, 0xFF, 0xF2, /* 12 WHITE */
    0x6E, 0x12, 0x1D, /* 13 ALM_BAR */
    0x24, 0x52, 0x39, /* 14 DIV */
    0x03, 0x0B, 0x08, /* 15 PLOT_BG */
};

typedef struct {
    char ch;
    uint8_t r[7];
} glyph5x7_t;

static const glyph5x7_t s_font[] = {
    {' ', {0x00,0x00,0x00,0x00,0x00,0x00,0x00}},
    {'-', {0x00,0x00,0x00,0x1F,0x00,0x00,0x00}},
    {'+', {0x00,0x04,0x04,0x1F,0x04,0x04,0x00}},
    {'.', {0x00,0x00,0x00,0x00,0x00,0x0C,0x0C}},
    {',', {0x00,0x00,0x00,0x00,0x04,0x04,0x08}},
    {':', {0x00,0x0C,0x0C,0x00,0x0C,0x0C,0x00}},
    {'/', {0x01,0x02,0x02,0x04,0x08,0x08,0x10}},
    {'0', {0x0E,0x11,0x13,0x15,0x19,0x11,0x0E}},
    {'1', {0x04,0x0C,0x04,0x04,0x04,0x04,0x0E}},
    {'2', {0x0E,0x11,0x01,0x02,0x04,0x08,0x1F}},
    {'3', {0x1E,0x01,0x01,0x0E,0x01,0x01,0x1E}},
    {'4', {0x02,0x06,0x0A,0x12,0x1F,0x02,0x02}},
    {'5', {0x1F,0x10,0x1E,0x01,0x01,0x11,0x0E}},
    {'6', {0x06,0x08,0x10,0x1E,0x11,0x11,0x0E}},
    {'7', {0x1F,0x01,0x02,0x04,0x08,0x08,0x08}},
    {'8', {0x0E,0x11,0x11,0x0E,0x11,0x11,0x0E}},
    {'9', {0x0E,0x11,0x11,0x0F,0x01,0x02,0x0C}},
    {'A', {0x0E,0x11,0x11,0x1F,0x11,0x11,0x11}},
    {'B', {0x1E,0x11,0x11,0x1E,0x11,0x11,0x1E}},
    {'C', {0x0E,0x11,0x10,0x10,0x10,0x11,0x0E}},
    {'D', {0x1C,0x12,0x11,0x11,0x11,0x12,0x1C}},
    {'E', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x1F}},
    {'F', {0x1F,0x10,0x10,0x1E,0x10,0x10,0x10}},
    {'G', {0x0E,0x11,0x10,0x17,0x11,0x11,0x0F}},
    {'H', {0x11,0x11,0x11,0x1F,0x11,0x11,0x11}},
    {'I', {0x0E,0x04,0x04,0x04,0x04,0x04,0x0E}},
    {'K', {0x11,0x12,0x14,0x18,0x14,0x12,0x11}},
    {'L', {0x10,0x10,0x10,0x10,0x10,0x10,0x1F}},
    {'M', {0x11,0x1B,0x15,0x15,0x11,0x11,0x11}},
    {'N', {0x11,0x19,0x15,0x13,0x11,0x11,0x11}},
    {'O', {0x0E,0x11,0x11,0x11,0x11,0x11,0x0E}},
    {'P', {0x1E,0x11,0x11,0x1E,0x10,0x10,0x10}},
    {'Q', {0x0E,0x11,0x11,0x11,0x15,0x12,0x0D}},
    {'R', {0x1E,0x11,0x11,0x1E,0x14,0x12,0x11}},
    {'S', {0x0F,0x10,0x10,0x0E,0x01,0x01,0x1E}},
    {'T', {0x1F,0x04,0x04,0x04,0x04,0x04,0x04}},
    {'U', {0x11,0x11,0x11,0x11,0x11,0x11,0x0E}},
    {'V', {0x11,0x11,0x11,0x11,0x11,0x0A,0x04}},
    {'W', {0x11,0x11,0x11,0x15,0x15,0x1B,0x11}},
    {'X', {0x11,0x11,0x0A,0x04,0x0A,0x11,0x11}},
    {'Y', {0x11,0x11,0x0A,0x04,0x04,0x04,0x04}},
    {'Z', {0x1F,0x01,0x02,0x04,0x08,0x10,0x1F}},
};

static uint8_t s_png_buf[PNG_BUF_CAP];

static const uint8_t *find_glyph(char c)
{
    char u = (char)toupper((unsigned char)c);
    for (size_t i = 0; i < sizeof(s_font) / sizeof(s_font[0]); ++i) {
        if (s_font[i].ch == u) return s_font[i].r;
    }
    return s_font[0].r;
}

static void draw_text_row(uint8_t *row, int y, int tx, int ty, const char *txt, uint8_t col)
{
    int gr = y - ty;
    if (gr < 0 || gr >= 7) return;
    int x = tx;
    for (const char *p = txt; *p; ++p) {
        const uint8_t *g = find_glyph(*p);
        uint8_t bits = g[gr];
        for (int b = 0; b < 5; ++b) {
            if (bits & (1u << (4 - b))) {
                int px = x + b;
                if (px >= 0 && px < RADAR_PNG_W) row[px] = col;
            }
        }
        x += 6;
        if (x >= RADAR_PNG_W) break;
    }
}

static void put_be32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)(v >> 16);
    p[2] = (uint8_t)(v >> 8);
    p[3] = (uint8_t)(v);
}

static void adler32_update(uint32_t *s1, uint32_t *s2, const uint8_t *buf, size_t len)
{
    uint32_t a = *s1, b = *s2;
    for (size_t i = 0; i < len; ++i) {
        a += buf[i];
        if (a >= 65521u) a -= 65521u;
        b += a;
        if (b >= 65521u) b -= 65521u;
    }
    *s1 = a;
    *s2 = b;
}

/* ---------- Minimal RFC 1951 Fixed-Huffman Bit Writer ---------- */

typedef struct {
    uint8_t  *dst;
    size_t    pos;
    size_t    cap;
    uint32_t  bitbuf;
    int       bitcnt;
    bool      overflow;
} bitw_t;

static void bw_put_lsb(bitw_t *bw, uint32_t val, int nbits)
{
    bw->bitbuf |= (val << bw->bitcnt);
    bw->bitcnt += nbits;
    while (bw->bitcnt >= 8) {
        if (bw->pos >= bw->cap) { bw->overflow = true; return; }
        bw->dst[bw->pos++] = (uint8_t)(bw->bitbuf & 0xFFu);
        bw->bitbuf >>= 8;
        bw->bitcnt -= 8;
    }
}

static uint32_t rev_bits(uint32_t v, int nbits)
{
    uint32_t r = 0;
    for (int i = 0; i < nbits; ++i) {
        r = (r << 1) | (v & 1u);
        v >>= 1;
    }
    return r;
}

static void bw_put_huff(bitw_t *bw, uint32_t code, int nbits)
{
    bw_put_lsb(bw, rev_bits(code, nbits), nbits);
}

static void bw_put_lit(bitw_t *bw, uint8_t b)
{
    if (b <= 143) bw_put_huff(bw, 0x30u + b, 8);
    else bw_put_huff(bw, 0x190u + (uint32_t)(b - 144), 9);
}

static void bw_put_match(bitw_t *bw, int len, int dist)
{
    static const uint16_t len_base[29] = {
        3,4,5,6,7,8,9,10,11,13,15,17,19,23,27,31,
        35,43,51,59,67,83,99,115,131,163,195,227,258
    };
    static const uint8_t len_ext[29] = {
        0,0,0,0,0,0,0,0,1,1,1,1,2,2,2,2,
        3,3,3,3,4,4,4,4,5,5,5,5,0
    };
    int k = 0;
    while (k < 28 && len >= (int)len_base[k + 1]) k++;
    int sym = 257 + k;
    if (sym <= 279) bw_put_huff(bw, (uint32_t)(sym - 256), 7);
    else bw_put_huff(bw, 0xC0u + (uint32_t)(sym - 280), 8);
    if (len_ext[k] > 0) {
        bw_put_lsb(bw, (uint32_t)(len - len_base[k]), len_ext[k]);
    }

    if (dist == 1) {
        bw_put_huff(bw, 0, 5); /* dist code 0: 1, 0 extra bits */
    } else {
        /* dist == 161 (ROW_BYTES): dist code 14 covers 129..192 with 6 extra bits */
        bw_put_huff(bw, 14, 5);
        bw_put_lsb(bw, (uint32_t)(dist - 129), 6);
    }
}

static void bw_flush(bitw_t *bw)
{
    if (bw->bitcnt > 0) {
        if (bw->pos >= bw->cap) { bw->overflow = true; return; }
        bw->dst[bw->pos++] = (uint8_t)(bw->bitbuf & 0xFFu);
        bw->bitbuf = 0;
        bw->bitcnt = 0;
    }
}

bool radar_png_build(const ld_snapshot_t *snap,
                     const sec_config_t *cfg,
                     int sim_csq,
                     bool sim_ok,
                     bool lamp_on,
                     bool siren_on,
                     const uint8_t **out_buf,
                     size_t *out_len)
{
    if (!snap || !cfg || !out_buf || !out_len) return false;

    size_t pos = 0;
    /* 1. Signature */
    static const uint8_t sig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    memcpy(s_png_buf + pos, sig, 8);
    pos += 8;

    /* 2. IHDR */
    put_be32(s_png_buf + pos, 13);
    memcpy(s_png_buf + pos + 4, "IHDR", 4);
    put_be32(s_png_buf + pos + 8, RADAR_PNG_W);
    put_be32(s_png_buf + pos + 12, RADAR_PNG_H);
    s_png_buf[pos + 16] = 4; /* 4-bit indexed */
    s_png_buf[pos + 17] = 3;
    s_png_buf[pos + 18] = 0;
    s_png_buf[pos + 19] = 0;
    s_png_buf[pos + 20] = 0;
    put_be32(s_png_buf + pos + 21, sys_crc32(s_png_buf + pos + 4, 17));
    pos += 25;

    /* 3. PLTE */
    put_be32(s_png_buf + pos, sizeof(s_plte));
    memcpy(s_png_buf + pos + 4, "PLTE", 4);
    memcpy(s_png_buf + pos + 8, s_plte, sizeof(s_plte));
    put_be32(s_png_buf + pos + 8 + sizeof(s_plte), sys_crc32(s_png_buf + pos + 4, 4 + sizeof(s_plte)));
    pos += 12 + sizeof(s_plte);

    /* 4. IDAT placeholder (length filled at end) */
    size_t idat_len_pos = pos;
    memcpy(s_png_buf + pos + 4, "IDAT", 4);
    pos += 8;
    size_t zlib_start = pos;

    /* zlib header (CMF=0x78, FLG=0x01) */
    s_png_buf[pos++] = 0x78;
    s_png_buf[pos++] = 0x01;

    bitw_t bw = {
        .dst = s_png_buf + pos,
        .pos = 0,
        .cap = PNG_BUF_CAP - pos - 32, /* reserve trailer + IEND */
        .bitbuf = 0,
        .bitcnt = 0,
        .overflow = false,
    };
    /* BFINAL=1, BTYPE=01 (fixed Huffman) -> 3 bits LSB-first */
    bw_put_lsb(&bw, 3u, 3);

    /* Precompute zone & mask box pixel coordinates */
    int zx0 = RADAR_OX + (int)lroundf((float)cfg->zone_xmin_mm * RADAR_SC);
    int zx1 = RADAR_OX + (int)lroundf((float)cfg->zone_xmax_mm * RADAR_SC);
    int zy0 = RADAR_OY - (int)lroundf((float)cfg->zone_ymax_mm * RADAR_SC);
    int zy1 = RADAR_OY - (int)lroundf((float)cfg->zone_ymin_mm * RADAR_SC);
    if (zx0 > zx1) { int t = zx0; zx0 = zx1; zx1 = t; }
    if (zy0 > zy1) { int t = zy0; zy0 = zy1; zy1 = t; }

    int mx0 = RADAR_OX + (int)lroundf((float)cfg->mask_xmin_mm * RADAR_SC);
    int mx1 = RADAR_OX + (int)lroundf((float)cfg->mask_xmax_mm * RADAR_SC);
    int my0 = RADAR_OY - (int)lroundf((float)cfg->mask_ymax_mm * RADAR_SC);
    int my1 = RADAR_OY - (int)lroundf((float)cfg->mask_ymin_mm * RADAR_SC);
    if (mx0 > mx1) { int t = mx0; mx0 = mx1; mx1 = t; }
    if (my0 > my1) { int t = my0; my0 = my1; my1 = t; }

    int tx[3], ty[3];
    uint8_t tcol[3];
    char tlbl[3][4];
    for (int i = 0; i < 3; ++i) {
        tx[i] = RADAR_OX + (int)lroundf((float)snap->targets[i].x_mm * RADAR_SC);
        ty[i] = RADAR_OY - (int)lroundf((float)snap->targets[i].y_mm * RADAR_SC);
        if (snap->targets[i].masked) tcol[i] = C_AMBER;
        else if (!snap->targets[i].inside) tcol[i] = C_GRAY;
        else tcol[i] = snap->alarm_active ? C_RED : C_GREEN;
        snprintf(tlbl[i], sizeof(tlbl[i]), "T%d", i + 1);
    }

    const char *hdr_state = snap->alarm_active ? "ALARM" : (snap->armed ? "ARMED" : "DISARM");
    uint8_t hdr_state_col = snap->alarm_active ? C_RED : (snap->armed ? C_AMBER : C_GRAY);

    char hdr_right[24];
    if (sim_ok) snprintf(hdr_right, sizeof(hdr_right), "%uHZ Q%d", (unsigned)snap->hz, sim_csq);
    else snprintf(hdr_right, sizeof(hdr_right), "%uHZ SIM--", (unsigned)snap->hz);

    char ftr[56];
    int first_act = -1;
    for (int i = 0; i < 3; ++i) {
        if (snap->targets[i].active) { first_act = i; break; }
    }
    if (first_act >= 0) {
        const ld_target_t *t = &snap->targets[first_act];
        snprintf(ftr, sizeof(ftr), "IN:%u T%d:%.1f,%.1fM L:%d S:%d",
                 (unsigned)snap->inside_count, first_act + 1,
                 (double)t->x_mm / 1000.0, (double)t->y_mm / 1000.0,
                 lamp_on ? 1 : 0, siren_on ? 1 : 0);
    } else {
        snprintf(ftr, sizeof(ftr), "IN:0 ACT:0  L:%d S:%d  %.1FX%.1FM",
                 lamp_on ? 1 : 0, siren_on ? 1 : 0,
                 (double)(cfg->zone_xmax_mm - cfg->zone_xmin_mm) / 1000.0,
                 (double)(cfg->zone_ymax_mm - cfg->zone_ymin_mm) / 1000.0);
    }

    int r_lo2[6], r_hi2[6];
    for (int m = 0; m < 6; ++m) {
        float r = (float)((m + 1) * 30);
        r_lo2[m] = (int)((r - 0.65f) * (r - 0.65f));
        r_hi2[m] = (int)((r + 0.65f) * (r + 0.65f));
    }
    static const float s_nx[5] = { 0.5000f,  0.8660f, 1.0f,  0.8660f,  0.5000f };
    static const float s_ny[5] = { 0.8660f,  0.5000f, 0.0f, -0.5000f, -0.8660f };

    uint32_t ad1 = 1, ad2 = 0;
    uint8_t row[RADAR_PNG_W];
    uint8_t packed[ROW_BYTES];
    uint8_t prev_packed[ROW_BYTES];

    for (int y = 0; y < RADAR_PNG_H; ++y) {
        if (y < 24) {
            memset(row, snap->alarm_active ? C_ALM_BAR : C_BAR, sizeof(row));
            draw_text_row(row, y, 8, 8, "LD2450 RADAR", C_GREEN);
            draw_text_row(row, y, 108, 8, hdr_state, hdr_state_col);
            draw_text_row(row, y, 226, 8, hdr_right, C_MINT);
        } else if (y == 24 || y == 220) {
            memset(row, snap->alarm_active ? C_RED : C_DIV, sizeof(row));
        } else if (y > 220) {
            memset(row, C_BAR, sizeof(row));
            draw_text_row(row, y, 8, 227, ftr, C_WHITE);
        } else {
            memset(row, C_PLOT_BG, sizeof(row));
            int dy = RADAR_OY - y;
            int dy2 = dy * dy;
            bool in_zone_y = (y >= zy0 && y <= zy1);
            bool on_zone_h = (y == zy0 || y == zy1);
            bool in_mask_y = cfg->mask_enabled && (y >= my0 && y <= my1);
            bool on_mask_h = cfg->mask_enabled && (y == my0 || y == my1);

            for (int x = 0; x < RADAR_PNG_W; ++x) {
                int dx = x - RADAR_OX;
                int d2 = dx * dx + dy2;

                if (in_zone_y && x >= zx0 && x <= zx1) row[x] = C_ZONE_FILL;

                if (dy >= 0 && d2 <= 181 * 181) {
                    int adx = (dx < 0) ? -dx : dx;
                    if (adx * 1000 <= dy * 1735) {
                        for (int m = 0; m < 6; ++m) {
                            if (d2 >= r_lo2[m] && d2 <= r_hi2[m]) {
                                row[x] = (m == 5) ? C_GRID_HI : C_GRID;
                                break;
                            }
                        }
                        for (int s = 0; s < 5; ++s) {
                            float pd = (float)dx * s_nx[s] + (float)dy * s_ny[s];
                            if (pd > -0.65f && pd < 0.65f) {
                                row[x] = C_GRID;
                                break;
                            }
                        }
                    }
                }

                if (on_zone_h && x >= zx0 && x <= zx1 && ((x / 5) & 1) == 0) row[x] = C_CYAN;
                else if (in_zone_y && (x == zx0 || x == zx1) && ((y / 5) & 1) == 0) row[x] = C_CYAN;

                if (on_mask_h && x >= mx0 && x <= mx1 && ((x / 4) & 1) == 0) row[x] = C_AMBER;
                else if (in_mask_y && (x == mx0 || x == mx1) && ((y / 4) & 1) == 0) row[x] = C_AMBER;
            }

            for (int m = 1; m <= 6; ++m) {
                int ly = RADAR_OY - m * 30 + 2;
                if (y >= ly && y < ly + 7) {
                    char lb[3] = { (char)('0' + m), 'M', '\0' };
                    draw_text_row(row, y, RADAR_OX + 4, ly, lb, C_MINT);
                }
            }

            draw_text_row(row, y, 6, 118, "-60", C_MINT);
            draw_text_row(row, y, 157, 25, "0", C_MINT);
            draw_text_row(row, y, 296, 118, "+60", C_MINT);

            if (zy0 >= 26 && zy0 < 208) {
                int lz = (zx0 + 4 < 4) ? 4 : (zx0 + 4);
                draw_text_row(row, y, lz, zy0 + 4, "ZONE", C_CYAN);
            }

            for (int i = 0; i < 3; ++i) {
                if (!snap->targets[i].active) continue;
                int tdy = y - ty[i];
                if (tdy >= -10 && tdy <= 10) {
                    for (int tdx = -10; tdx <= 10; ++tdx) {
                        int px = tx[i] + tdx;
                        if (px < 0 || px >= RADAR_PNG_W) continue;
                        int td2 = tdx * tdx + tdy * tdy;
                        if (td2 <= 16 || (td2 >= 49 && td2 <= 68)) row[px] = tcol[i];
                    }
                }
                int lx = tx[i] + 10;
                int ly = ty[i] - 4;
                if (lx > RADAR_PNG_W - 14) lx = tx[i] - 18;
                if (lx < 2) lx = 2;
                if (ly < 26) ly = 26;
                if (ly > 211) ly = 211;
                draw_text_row(row, y, lx, ly, tlbl[i], C_WHITE);
            }

            int sdy = y - RADAR_OY;
            if (sdy >= -4 && sdy <= 4) {
                for (int sdx = -4; sdx <= 4; ++sdx) {
                    if (sdx * sdx + sdy * sdy <= 11) {
                        int px = RADAR_OX + sdx;
                        if (px >= 0 && px < RADAR_PNG_W) row[px] = C_GREEN;
                    }
                }
            }
        }

        packed[0] = 0;
        for (int i = 0; i < RADAR_PNG_W / 2; ++i) {
            packed[1 + i] = (uint8_t)((row[2 * i] << 4) | (row[2 * i + 1] & 0x0F));
        }

        adler32_update(&ad1, &ad2, packed, ROW_BYTES);

        /* Compress scanline into fixed-Huffman DEFLATE stream */
        int i = 0;
        while (i < ROW_BYTES) {
            int rem = ROW_BYTES - i;
            int rle_len = 0;
            if (i > 0 || y > 0) {
                uint8_t pb = (i > 0) ? packed[i - 1] : prev_packed[ROW_BYTES - 1];
                while (rle_len < rem && rle_len < 258 && packed[i + rle_len] == pb) rle_len++;
            }
            int up_len = 0;
            if (y > 0) {
                while (up_len < rem && up_len < 258 && packed[i + up_len] == prev_packed[i + up_len]) up_len++;
            }
            if (rle_len >= 3 && rle_len >= up_len) {
                bw_put_match(&bw, rle_len, 1);
                i += rle_len;
            } else if (up_len >= 3) {
                bw_put_match(&bw, up_len, ROW_BYTES);
                i += up_len;
            } else {
                bw_put_lit(&bw, packed[i]);
                i++;
            }
            if (bw.overflow) return false;
        }
        memcpy(prev_packed, packed, ROW_BYTES);
    }

    /* End-of-block symbol (256 = 7 bits 0x00) + byte align */
    bw_put_huff(&bw, 0, 7);
    bw_flush(&bw);
    if (bw.overflow) return false;
    pos += bw.pos;

    /* Adler32 trailer (big-endian) */
    put_be32(s_png_buf + pos, (ad2 << 16) | ad1);
    pos += 4;

    /* Fill IDAT length & CRC32 */
    uint32_t zlib_len = (uint32_t)(pos - zlib_start);
    put_be32(s_png_buf + idat_len_pos, zlib_len);
    put_be32(s_png_buf + pos, sys_crc32(s_png_buf + idat_len_pos + 4, 4 + zlib_len));
    pos += 4;

    /* IEND */
    static const uint8_t iend[12] = {
        0x00, 0x00, 0x00, 0x00,
        'I',  'E',  'N',  'D',
        0xAE, 0x42, 0x60, 0x82
    };
    memcpy(s_png_buf + pos, iend, sizeof(iend));
    pos += sizeof(iend);

    *out_buf = s_png_buf;
    *out_len = pos;
    return true;
}

/* ---------- Option A Pure Color-Block Live Graph (11x7, zero ASCII lines) ---------- */

void radar_format_live_blocks(const ld_snapshot_t *snap,
                              const sec_config_t *cfg,
                              int csq,
                              bool lamp_on,
                              bool siren_on,
                              const cam_vision_t *vis,
                              char *out,
                              size_t out_sz)
{
    if (!snap || !cfg || !out || out_sz == 0) return;

    char ts[24];
    sys_rtc_fmt((uint32_t)sys_rtc_now_unix(), (uint32_t)(esp_timer_get_time() / 1000000LL), ts, sizeof(ts));
    const char *short_t = (strlen(ts) >= 19) ? (ts + 11) : ts;

    int pos = snprintf(out, out_sz, "LIVE %s · %s · %uHz\n\n",
                       short_t, alarm_fsm_state_name(alarm_fsm_get_state()),
                       (unsigned)snap->hz);

    /* 7 rows (y = 6000 mm down to 0 mm) x 11 cols (x = -3000 mm to +3000 mm) */
    const int rows = 7;
    const int cols = 11;
    uint8_t grid[7][11]; /* 0=BG, 1=ZONE, 2=MASK, 3=OUT_T, 4=IN_T, 5=ALARM_T, 6=ORIGIN */
    memset(grid, 0, sizeof(grid));

    for (int r = 0; r < rows; ++r) {
        int32_t ym = (int32_t)((rows - 1 - r) * 1000);
        for (int c = 0; c < cols; ++c) {
            int32_t xm = (int32_t)((c - 5) * 600);
            if (xm >= cfg->zone_xmin_mm && xm <= cfg->zone_xmax_mm &&
                ym >= cfg->zone_ymin_mm && ym <= cfg->zone_ymax_mm) {
                grid[r][c] = 1;
            }
            if (cfg->mask_enabled &&
                xm >= cfg->mask_xmin_mm && xm <= cfg->mask_xmax_mm &&
                ym >= cfg->mask_ymin_mm && ym <= cfg->mask_ymax_mm) {
                grid[r][c] = 2;
            }
        }
    }
    grid[6][5] = 6; /* Radar sensor origin (0,0) */

    for (int i = 0; i < 3; ++i) {
        const ld_target_t *t = &snap->targets[i];
        if (!t->active) continue;
        int c = (int)lroundf((float)t->x_mm / 600.0f) + 5;
        int r = (rows - 1) - (int)lroundf((float)t->y_mm / 1000.0f);
        if (c < 0) c = 0;
        if (c >= cols) c = cols - 1;
        if (r < 0) r = 0;
        if (r >= rows) r = rows - 1;
        if (t->inside) grid[r][c] = snap->alarm_active ? 5 : 4;
        else grid[r][c] = 3;
    }

    static const char *glyphs[7] = {
        "\xE2\xAC\x9B",         /* ⬛ outside */
        "\xF0\x9F\x9F\xA6",     /* 🟦 room zone */
        "\xF0\x9F\x9F\xA8",     /* 🟨 mask zone */
        "\xE2\xAC\x9C",         /* ⬜ target outside */
        "\xF0\x9F\x9F\xA2",     /* 🟢 target inside */
        "\xF0\x9F\x94\xB4",     /* 🔴 alarm target */
        "\xF0\x9F\x93\xA1",     /* 📡 sensor origin */
    };

    for (int r = 0; r < rows && pos + 80 < (int)out_sz; ++r) {
        for (int c = 0; c < cols; ++c) {
            pos += snprintf(out + pos, out_sz - pos, "%s", glyphs[grid[r][c]]);
        }
        int ym_lbl = (rows - 1 - r);
        if ((ym_lbl % 2) == 0) {
            pos += snprintf(out + pos, out_sz - pos, " %dm\n", ym_lbl);
        } else {
            pos += snprintf(out + pos, out_sz - pos, "\n");
        }
    }

    pos += snprintf(out + pos, out_sz - pos, "\n");
    if (snap->active_count == 0) {
        pos += snprintf(out + pos, out_sz - pos, "No targets in range\n");
    } else {
        for (int i = 0; i < 3 && pos + 80 < (int)out_sz; ++i) {
            const ld_target_t *t = &snap->targets[i];
            if (!t->active) continue;
            const char *dot = t->inside ? (snap->alarm_active ? "\xF0\x9F\x94\xB4" : "\xF0\x9F\x9F\xA2") : "\xE2\xAC\x9C";
            pos += snprintf(out + pos, out_sz - pos,
                            "%s T%d %+.2f,%.2fm · %+dcm/s · %s\n",
                            dot, i + 1,
                            (double)t->x_mm / 1000.0, (double)t->y_mm / 1000.0,
                            (int)t->speed_cms,
                            t->masked ? "MASK" : (t->inside ? "IN" : "OUT"));
        }
    }

    if (pos + 64 < (int)out_sz) {
        if (vis) {
            snprintf(out + pos, out_sz - pos, "Lamp:%s · Siren:%s · Q:%d · Vis:%u%%",
                     lamp_on ? "ON" : "OFF", siren_on ? "ON" : "OFF",
                     csq, (unsigned)vis->vis_max);
        } else {
            snprintf(out + pos, out_sz - pos, "Lamp:%s · Siren:%s · Q:%d",
                     lamp_on ? "ON" : "OFF", siren_on ? "ON" : "OFF", csq);
        }
    }
}
