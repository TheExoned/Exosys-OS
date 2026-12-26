#include "ExoBoyEngine.h"
#include "KinEngine.h"
#include "NetworkEngine.h"
#include "esp_heap_caps.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

extern volatile int  real_batt_pct;
extern volatile bool is_charging;
extern float         current_soc_temp;
extern bool          thermal_throttle_active;

static constexpr int   EXOBOY_W  = 372;
static constexpr int   EXOBOY_H  = 200;
static constexpr float CAM_COS_P = 0.987688f;
static constexpr float CAM_SIN_P = 0.156434f;
static constexpr float CAM_DIST  = 216.0f;
static constexpr float CAM_FOCAL = 376.0f; // +28% presencia en pantalla
static constexpr float PIVOT_Y   = 42.0f;
static constexpr float SCREEN_CX = 186.0f;
static constexpr float SCREEN_CY = 96.0f;

enum ExoState : uint8_t {
    ST_IDLE = 0, ST_WALK_ROOM, ST_INSPECT, ST_GREET, ST_IMPATIENT, ST_ANNOYED,
    ST_REPAIR, ST_GAMING, ST_SELF_CHARGE,
    ST_WALK, ST_RUN, ST_EXHAUSTED, ST_CHARGING, ST_LOW_BATT,
    ST_THERMAL, ST_SHOCK, ST_DAZED, ST_SLEEP
};

struct Vec2 { float x, y; };
struct Vec3 { float x, y, z; };
struct Proj { float sx, sy, sc, z; };
struct Mat3 { uint16_t hi, mid, dark, far_mid, far_dark; };

enum CmdType : uint8_t { CMD_CAPSULE = 0, CMD_QUAD, CMD_SPHERE, CMD_HEAD, CMD_BOLT, CMD_SPARK, CMD_CONSOLE };

struct RenderCmd {
    CmdType  type;
    float    z_sort;
    Vec2     p[4];
    float    r0, r1;
    uint16_t col0, col1, col2, col3;
    uint8_t  flags;
};

static constexpr int MAX_CMDS = 128;
static RenderCmd     cmd_q[MAX_CMDS];
static int           cmd_n = 0;

static uint16_t *     eb_fb      = NULL;
static uint16_t *     eb_bg      = NULL;
static uint16_t *     draw_dst   = NULL;
static bool           bg_valid   = false;
static bool           bg_alert   = false;
static lv_image_dsc_t eb_dsc     = {};
static lv_obj_t *     eb_img     = NULL;
static lv_obj_t *     eb_sub_box = NULL;
static lv_obj_t *     eb_sub_bar = NULL;
static lv_obj_t *     eb_sub_lbl = NULL;
static bool           eb_ready   = false;

static uint32_t   last_tick_ms       = 0;
static float      anim_t             = 0.0f;
static float      gait_phase         = 0.0f;
static float      step_squash        = 0.0f;
static float      bored_s            = 0.0f;
static float      fatigue            = 0.0f;
static bool       exhausted_latch    = false;
static uint32_t   shock_start_ms     = 0;
static uint32_t   dazed_until_ms     = 0;
static int        current_sats       = 0;

static float      op_x               = 0.0f;
static float      target_x           = 0.0f;
static ExoStation active_station     = EXO_ST_NONE;
static bool       silent_patrol      = false;
static bool       station_arrived    = false;
static bool       station_announced  = false;
static uint32_t   station_hold_until = 0;
static uint32_t   greet_until_ms     = 0;
static uint32_t   annoyed_until_ms   = 0;
static uint8_t    poke_count         = 0;
static uint32_t   last_poke_ms       = 0;
static uint8_t    idle_routine_idx   = 0;
static uint8_t    patrol_seq_idx     = 0;
static float      room_slide         = 0.0f;
static float      cam_shake_x        = 0.0f;
static float      cam_shake_y        = 0.0f;

static float      last_op_sx         = 186.0f;
static float      last_op_head_y     = 24.0f;
static float      last_op_feet_y     = 166.0f;

static char       speech_text[44]    = "";
static uint32_t   speech_until_ms    = 0;
static uint32_t   speech_hex         = 0xFFB82E;
static bool       speech_dirty       = false;
static bool       sub_visible        = false;

static constexpr int OSC_N = 40;
static int8_t     osc_buf[OSC_N]     = {};
static uint8_t    osc_head           = 0;
static float      osc_spike          = 0.0f;
static uint32_t   osc_sample_ms      = 0;

static float      pelvis_yaw         = 0.12f;
static float      chest_yaw          = 0.14f;
static float      head_yaw           = 0.10f;
static float      head_pitch         = 0.0f;
static float      head_roll          = 0.0f;
static float      glance_yaw         = -0.22f;
static float      glance_pitch       = 0.0f;
static uint32_t   next_glance_ms     = 2200;

static bool       pose_inited        = false;
static float      cur_hip_y          = 23.5f;
static float      cur_lean_z         = 0.0f;
static float      cur_boot_pit_r     = 0.0f;
static float      cur_boot_pit_l     = 0.0f;
static Vec3       cur_foot_r_l       = { -5.8f, 2.2f, 12.2f };
static Vec3       cur_foot_l_l       = { +5.8f, 2.2f, 12.2f };
static Vec3       cur_hand_r_l       = { -11.0f, 26.5f, 8.2f };
static Vec3       cur_hand_l_l       = { +11.0f, 26.5f, 8.2f };

struct Particle3D { Vec3 p, v; float life; uint8_t kind; };
static Particle3D parts[14] = {};

// =====================================================================
// ALGEBRA 3D + PROYECCION + IK
// =====================================================================
static inline uint16_t rgb565(uint32_t hex) {
    return (uint16_t)((((hex >> 16) & 0xF8U) << 8) | (((hex >> 8) & 0xFCU) << 3) | ((hex & 0xFFU) >> 3));
}
static inline float clampf(float v, float lo, float hi) { return (v < lo) ? lo : ((v > hi) ? hi : v); }
static inline Vec3  v3_add(Vec3 a, Vec3 b)  { return { a.x + b.x, a.y + b.y, a.z + b.z }; }
static inline Vec3  v3_sub(Vec3 a, Vec3 b)  { return { a.x - b.x, a.y - b.y, a.z - b.z }; }
static inline Vec3  v3_mul(Vec3 a, float s) { return { a.x * s,   a.y * s,   a.z * s   }; }
static inline float v3_dot(Vec3 a, Vec3 b)  { return a.x * b.x + a.y * b.y + a.z * b.z; }
static inline Vec3  v3_lerp(Vec3 a, Vec3 b, float f) { return { a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.z + (b.z - a.z) * f }; }

static inline Vec3 v3_norm(Vec3 a) {
    float l2 = v3_dot(a, a);
    if (l2 < 1e-6f) return { 0.0f, 1.0f, 0.0f };
    float inv = 1.0f / sqrtf(l2);
    return { a.x * inv, a.y * inv, a.z * inv };
}
static inline Vec3 v3_cross(Vec3 a, Vec3 b) {
    return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x };
}
static inline Vec3 rot_y(Vec3 v, float cy, float sy) {
    return { v.x * cy + v.z * sy, v.y, -v.x * sy + v.z * cy };
}
static inline Vec3 rot_head(Vec3 v, float cy, float sy, float cp, float sp, float cr, float sr) {
    float x1 = v.x * cr - v.y * sr, y1 = v.x * sr + v.y * cr, z1 = v.z;
    float y2 = y1 * cp - z1 * sp,   z2 = y1 * sp + z1 * cp;
    return { x1 * cy + z2 * sy, y2, -x1 * sy + z2 * cy };
}
static inline Proj project3d(Vec3 w) {
    float ry = w.y - PIVOT_Y;
    float yv = ry * CAM_COS_P - w.z * CAM_SIN_P;
    float zv = ry * CAM_SIN_P + w.z * CAM_COS_P;
    float dist = CAM_DIST - zv;
    if (dist < 40.0f) dist = 40.0f;
    float sc = CAM_FOCAL / dist;
    return { SCREEN_CX + cam_shake_x + w.x * sc, SCREEN_CY + cam_shake_y - yv * sc, sc, zv };
}

static void solve_ik_3d(Vec3 root, Vec3 target, float l1, float l2, Vec3 pole_dir, Vec3 * out_joint, Vec3 * out_end) {
    Vec3 d = v3_sub(target, root);
    float len = sqrtf(v3_dot(d, d));
    if (len < 0.001f) len = 0.001f;
    float cd = clampf(len, fabsf(l1 - l2) + 0.5f, (l1 + l2) - 0.12f);
    Vec3 u = v3_mul(d, 1.0f / len);
    Vec3 p = v3_sub(pole_dir, v3_mul(u, v3_dot(pole_dir, u)));
    float plen2 = v3_dot(p, p);
    if (plen2 < 1e-4f) { p = v3_cross(u, { 0.0f, 1.0f, 0.0f }); plen2 = v3_dot(p, p); }
    p = v3_mul(p, 1.0f / sqrtf(fmaxf(plen2, 1e-6f)));
    float a = (l1 * l1 + cd * cd - l2 * l2) / (2.0f * cd);
    float h = sqrtf(fmaxf(0.0f, l1 * l1 - a * a));
    *out_joint = v3_add(root, v3_add(v3_mul(u, a), v3_mul(p, h)));
    *out_end   = v3_add(root, v3_mul(u, cd));
}

// =====================================================================
// MATERIALES DE ALTO CONTRASTE (SEPARACION FIGURA-FONDO) + RIM-LIGHT
// =====================================================================
struct OperatorMats {
    Mat3 suit, pad, armor, gloves, sole, hose, watch, chair_metal, canister, welder;
    uint16_t vest_hi, vest_lit, vest_mid, vest_dark, vest_seam;
    uint16_t pouch_lit, pouch_dark, strap_hi, buckle_hi;
    uint16_t helm_hi, helm_lit, helm_mid, helm_dark, helm_rim;
    uint16_t mask_lit, mask_mid, mask_dark, glass_bg, glass_rim;
    uint16_t core_hi, core_mid, core_dim;
    uint16_t rim_tint;
};

static uint16_t compute_room_rim_tint(ExoState st, float world_x) {
    if (st == ST_SHOCK || current_soc_temp >= 55.0f) return rgb565(0x8C2020);
    if (st == ST_REPAIR)      return rgb565(0x66D6FF);
    if (st == ST_SELF_CHARGE) return rgb565(0xE0A030);
    if (world_x < -64.0f)     return rgb565(0x36962C);
    if (world_x < -36.0f)     return rgb565(0x308450);
    if (world_x < -12.0f)     return rgb565(0x2C7E9E);
    if (world_x > 70.0f)      return rgb565(0x2C849E);
    if (world_x > 38.0f)      return rgb565(0x308A44);
    if (world_x > 14.0f)      return rgb565(0x8A7624);
    return rgb565(0x62788F);
}

static OperatorMats get_operator_mats(ExoState st, float world_x) {
    OperatorMats m;
    // Traje titanio mas brillante para destacarse siempre frente a las consolas oscuras
    m.suit        = { rgb565(0xF2F8FF), rgb565(0xB4C6D6), rgb565(0x5E6F80), rgb565(0x8799AA), rgb565(0x414F5E) };
    m.pad         = { rgb565(0x5A697A), rgb565(0x37424F), rgb565(0x1B222A), rgb565(0x28313D), rgb565(0x12171E) };
    m.armor       = { rgb565(0x6D7E91), rgb565(0x44515E), rgb565(0x232B33), rgb565(0x333D47), rgb565(0x161C22) };
    m.gloves      = { rgb565(0x46525E), rgb565(0x2A323B), rgb565(0x14191F), rgb565(0x1F262E), rgb565(0x0E1217) };
    m.sole        = { rgb565(0x2B3036), rgb565(0x191C20), rgb565(0x0D0F12), rgb565(0x14171A), rgb565(0x080A0D) };
    m.hose        = { rgb565(0x485461), rgb565(0x2B333D), rgb565(0x161B21), rgb565(0x202730), rgb565(0x0E1217) };
    m.watch       = { rgb565(0x66F2FF), rgb565(0x1F8A9C), rgb565(0x0E3D47), rgb565(0x166370), rgb565(0x09272E) };
    m.chair_metal = { rgb565(0x4A5866), rgb565(0x2D3842), rgb565(0x182026), rgb565(0x212930), rgb565(0x12171C) };
    m.canister    = { rgb565(0xB4C8DB), rgb565(0x6C8094), rgb565(0x33404D), rgb565(0x4D5E6E), rgb565(0x212A33) };
    m.welder      = { rgb565(0xE8F8FF), rgb565(0x628096), rgb565(0x263440), rgb565(0x425666), rgb565(0x182129) };

    m.vest_hi = rgb565(0x52606E); m.vest_lit = rgb565(0x35404A); m.vest_mid = rgb565(0x232B33);
    m.vest_dark = rgb565(0x151A21); m.vest_seam = rgb565(0x090C0F);
    m.pouch_lit = rgb565(0x465260); m.pouch_dark = rgb565(0x1A2027);
    m.strap_hi = rgb565(0x708294); m.buckle_hi = rgb565(0xC8D8E8);

    m.helm_hi = rgb565(0x7D90A3); m.helm_lit = rgb565(0x505F6E); m.helm_mid = rgb565(0x2F3944);
    m.helm_dark = rgb565(0x192028); m.helm_rim = rgb565(0x0E1217);
    m.mask_lit = rgb565(0x556473); m.mask_mid = rgb565(0x323C47); m.mask_dark = rgb565(0x181E24);
    m.glass_bg = rgb565(0x05090D); m.glass_rim = rgb565(0x788C9E);
    m.rim_tint = compute_room_rim_tint(st, world_x);

    if (st == ST_SHOCK || st == ST_LOW_BATT || st == ST_THERMAL) {
        m.core_hi = rgb565(0xFFE0E0); m.core_mid = rgb565(0xFF2828); m.core_dim = rgb565(0x7A1010);
    } else if (st == ST_ANNOYED) {
        m.core_hi = rgb565(0xFFE2C2); m.core_mid = rgb565(0xFF551A); m.core_dim = rgb565(0x822408);
    } else if (st == ST_CHARGING || st == ST_REPAIR || (st == ST_INSPECT && (active_station == EXO_ST_RF || active_station == EXO_ST_GNSS))) {
        m.core_hi = rgb565(0xF0FEFF); m.core_mid = rgb565(0x38E8FF); m.core_dim = rgb565(0x126273);
    } else if (st == ST_SLEEP) {
        m.core_hi = rgb565(0xBA842A); m.core_mid = rgb565(0x7A5214); m.core_dim = rgb565(0x362208);
    } else {
        m.core_hi = rgb565(0xFFF6D1); m.core_mid = rgb565(0xFFC038); m.core_dim = rgb565(0x8A520A);
    }
    return m;
}

// =====================================================================
// RASTERIZADOR SCANLINE (SOPORTA eb_fb O CACHE eb_bg)
// =====================================================================
static inline void put_px(int x, int y, uint16_t col) {
    if ((unsigned)x < (unsigned)EXOBOY_W && (unsigned)y < (unsigned)EXOBOY_H) draw_dst[y * EXOBOY_W + x] = col;
}

static void fill_rect(int x, int y, int w, int h, uint16_t col) {
    int x0 = x < 0 ? 0 : x, y0 = y < 0 ? 0 : y;
    int x1 = x + w - 1; if (x1 >= EXOBOY_W) x1 = EXOBOY_W - 1;
    int y1 = y + h - 1; if (y1 >= EXOBOY_H) y1 = EXOBOY_H - 1;
    for (int yy = y0; yy <= y1; yy++) {
        uint16_t * row = draw_dst + yy * EXOBOY_W;
        for (int xx = x0; xx <= x1; xx++) row[xx] = col;
    }
}

static void draw_rect_outline(int x, int y, int w, int h, uint16_t col) {
    fill_rect(x, y, w, 1, col); fill_rect(x, y + h - 1, w, 1, col);
    fill_rect(x, y, 1, h, col); fill_rect(x + w - 1, y, 1, h, col);
}

static void draw_line(int x0, int y0, int x1, int y1, uint16_t col) {
    int dx = abs(x1 - x0), sx = (x0 < x1) ? 1 : -1;
    int dy = -abs(y1 - y0), sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    while (true) {
        put_px(x0, y0, col);
        if (x0 == x1 && y0 == y1) break;
        int e2 = err << 1;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static void draw_line_bold(int x0, int y0, int x1, int y1, uint16_t col) {
    draw_line(x0, y0, x1, y1, col); draw_line(x0 + 1, y0, x1 + 1, y1, col); draw_line(x0, y0 + 1, x1, y1 + 1, col);
}

#define G5(r0,r1,r2,r3,r4) (((uint32_t)(r0)<<16)|((uint32_t)(r1)<<12)|((uint32_t)(r2)<<8)|((uint32_t)(r3)<<4)|(uint32_t)(r4))
static uint32_t glyph4x5(char ch) {
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 32);
    switch (ch) {
        case '0': return G5(0x6,0x9,0x9,0x9,0x6); case '1': return G5(0x2,0x6,0x2,0x2,0x7);
        case '2': return G5(0x6,0x9,0x2,0x4,0xF); case '3': return G5(0xE,0x1,0x6,0x1,0xE);
        case '4': return G5(0x9,0x9,0xF,0x1,0x1); case '5': return G5(0xF,0x8,0xE,0x1,0xE);
        case '6': return G5(0x6,0x8,0xE,0x9,0x6); case '7': return G5(0xF,0x1,0x2,0x4,0x4);
        case '8': return G5(0x6,0x9,0x6,0x9,0x6); case '9': return G5(0x6,0x9,0x7,0x1,0x6);
        case 'A': return G5(0x6,0x9,0xF,0x9,0x9); case 'B': return G5(0xE,0x9,0xE,0x9,0xE);
        case 'C': return G5(0x7,0x8,0x8,0x8,0x7); case 'D': return G5(0xE,0x9,0x9,0x9,0xE);
        case 'E': return G5(0xF,0x8,0xE,0x8,0xF); case 'F': return G5(0xF,0x8,0xE,0x8,0x8);
        case 'G': return G5(0x7,0x8,0xB,0x9,0x7); case 'H': return G5(0x9,0x9,0xF,0x9,0x9);
        case 'I': return G5(0x7,0x2,0x2,0x2,0x7); case 'J': return G5(0x1,0x1,0x1,0x9,0x6);
        case 'K': return G5(0x9,0xA,0xC,0xA,0x9); case 'L': return G5(0x8,0x8,0x8,0x8,0xF);
        case 'M': return G5(0x9,0xF,0xF,0x9,0x9); case 'N': return G5(0x9,0xD,0xB,0x9,0x9);
        case 'O': return G5(0x6,0x9,0x9,0x9,0x6); case 'P': return G5(0xE,0x9,0xE,0x8,0x8);
        case 'Q': return G5(0x6,0x9,0x9,0xA,0x5); case 'R': return G5(0xE,0x9,0xE,0xA,0x9);
        case 'S': return G5(0x7,0x8,0x6,0x1,0xE); case 'T': return G5(0xE,0x4,0x4,0x4,0x4);
        case 'U': return G5(0x9,0x9,0x9,0x9,0x6); case 'V': return G5(0xA,0xA,0xA,0xA,0x4);
        case 'W': return G5(0x9,0x9,0xF,0xF,0x9); case 'X': return G5(0x9,0x9,0x6,0x9,0x9);
        case 'Y': return G5(0xA,0xA,0x4,0x4,0x4); case 'Z': return G5(0xF,0x2,0x4,0x8,0xF);
        case '.': return G5(0x0,0x0,0x0,0x0,0x4); case ':': return G5(0x0,0x4,0x0,0x4,0x0);
        case '%': return G5(0x9,0x2,0x4,0x8,0x9); case '+': return G5(0x0,0x4,0xE,0x4,0x0);
        case '-': return G5(0x0,0x0,0xE,0x0,0x0); case '!': return G5(0x4,0x4,0x4,0x0,0x4);
        case '/': return G5(0x1,0x2,0x2,0x4,0x8); case '^': return G5(0x6,0x6,0x0,0x0,0x0);
        default:  return 0;
    }
}

static void draw_text_4x5(int x, int y, const char * s, uint16_t col) {
    int cx = x;
    while (*s) {
        uint32_t g = glyph4x5(*s++);
        if (g) {
            for (int r = 0; r < 5; r++) {
                uint8_t bits = (uint8_t)((g >> ((4 - r) * 4)) & 0x0FU);
                for (int c = 0; c < 4; c++) if (bits & (0x08U >> c)) put_px(cx + c, y + r, col);
            }
        }
        cx += 5;
    }
}

static void draw_text_2x(int x, int y, const char * s, uint16_t col) {
    int cx = x;
    while (*s) {
        uint32_t g = glyph4x5(*s++);
        if (g) {
            for (int r = 0; r < 5; r++) {
                uint8_t bits = (uint8_t)((g >> ((4 - r) * 4)) & 0x0FU);
                for (int c = 0; c < 4; c++) if (bits & (0x08U >> c)) fill_rect(cx + c * 2, y + r * 2, 2, 2, col);
            }
        }
        cx += 10;
    }
}

static void fill_triangle_2d(Vec2 v0, Vec2 v1, Vec2 v2, uint16_t col) {
    if (v0.y > v1.y) { Vec2 t = v0; v0 = v1; v1 = t; }
    if (v1.y > v2.y) { Vec2 t = v1; v1 = v2; v2 = t; }
    if (v0.y > v1.y) { Vec2 t = v0; v0 = v1; v1 = t; }
    float dy02 = v2.y - v0.y;
    if (dy02 < 0.05f) return;
    int y0 = (int)ceilf(v0.y - 0.5f), y1 = (int)floorf(v2.y - 0.5f);
    if (y0 < 0) y0 = 0; if (y1 >= EXOBOY_H) y1 = EXOBOY_H - 1;
    float dy01 = v1.y - v0.y, dy12 = v2.y - v1.y, inv02 = 1.0f / dy02;
    float inv01 = (dy01 > 0.05f) ? (1.0f / dy01) : 0.0f;
    float inv12 = (dy12 > 0.05f) ? (1.0f / dy12) : 0.0f;
    for (int y = y0; y <= y1; y++) {
        float fy = (float)y + 0.5f;
        float xa = v0.x + (v2.x - v0.x) * ((fy - v0.y) * inv02);
        float xb = (fy < v1.y)
            ? ((inv01 > 0.0f) ? (v0.x + (v1.x - v0.x) * ((fy - v0.y) * inv01)) : v1.x)
            : ((inv12 > 0.0f) ? (v1.x + (v2.x - v1.x) * ((fy - v1.y) * inv12)) : v1.x);
        if (xa > xb) { float t = xa; xa = xb; xb = t; }
        int x0 = (int)ceilf(xa - 0.5f), x1 = (int)floorf(xb - 0.5f);
        if (x0 < 0) x0 = 0; if (x1 >= EXOBOY_W) x1 = EXOBOY_W - 1;
        if (x0 <= x1) { uint16_t * row = draw_dst + y * EXOBOY_W; for (int x = x0; x <= x1; x++) row[x] = col; }
    }
}

static inline void fill_convex_quad(Vec2 p0, Vec2 p1, Vec2 p2, Vec2 p3, uint16_t col) {
    fill_triangle_2d(p0, p1, p2, col);
    fill_triangle_2d(p0, p2, p3, col);
}

static void fill_circle(float cx, float cy, float r, uint16_t col) {
    if (r <= 0.4f) return;
    int y0 = (int)ceilf(cy - r), y1 = (int)floorf(cy + r);
    if (y0 < 0) y0 = 0; if (y1 >= EXOBOY_H) y1 = EXOBOY_H - 1;
    float r2 = r * r;
    for (int y = y0; y <= y1; y++) {
        float dy = (float)y - cy, s2 = r2 - dy * dy;
        if (s2 < 0.0f) continue;
        float sp = sqrtf(s2);
        int x0 = (int)ceilf(cx - sp), x1 = (int)floorf(cx + sp);
        if (x0 < 0) x0 = 0; if (x1 >= EXOBOY_W) x1 = EXOBOY_W - 1;
        uint16_t * row = draw_dst + y * EXOBOY_W;
        for (int x = x0; x <= x1; x++) row[x] = col;
    }
}

static void draw_circle_outline(int cx, int cy, int r, uint16_t col) {
    int x = r, y = 0, err = 1 - r;
    while (x >= y) {
        put_px(cx + x, cy + y, col); put_px(cx + y, cy + x, col); put_px(cx - y, cy + x, col); put_px(cx - x, cy + y, col);
        put_px(cx - x, cy - y, col); put_px(cx - y, cy - x, col); put_px(cx + y, cy - x, col); put_px(cx + x, cy - y, col);
        y++;
        if (err < 0) err += 2 * y + 1;
        else { x--; err += 2 * (y - x + 1); }
    }
}

static void fill_ellipse(float cx, float cy, float rx, float ry, uint16_t col) {
    if (rx <= 0.4f || ry <= 0.4f) return;
    int y0 = (int)ceilf(cy - ry), y1 = (int)floorf(cy + ry);
    if (y0 < 0) y0 = 0; if (y1 >= EXOBOY_H) y1 = EXOBOY_H - 1;
    float inv_ry = 1.0f / ry;
    for (int y = y0; y <= y1; y++) {
        float ny = ((float)y - cy) * inv_ry, rem = 1.0f - ny * ny;
        if (rem < 0.0f) continue;
        float sp = rx * sqrtf(rem);
        int x0 = (int)ceilf(cx - sp), x1 = (int)floorf(cx + sp);
        if (x0 < 0) x0 = 0; if (x1 >= EXOBOY_W) x1 = EXOBOY_W - 1;
        uint16_t * row = draw_dst + y * EXOBOY_W;
        for (int x = x0; x <= x1; x++) row[x] = col;
    }
}

static void draw_sphere_4tone(float cx, float cy, float r, uint16_t col_hi, uint16_t col_mid, uint16_t col_dark, uint16_t col_rim) {
    if (r <= 0.5f) return;
    int y0 = (int)ceilf(cy - r), y1 = (int)floorf(cy + r);
    if (y0 < 0) y0 = 0; if (y1 >= EXOBOY_H) y1 = EXOBOY_H - 1;
    float r2 = r * r, th_hi = r * 0.36f, th_mid = -r * 0.18f, th_rim = -r * 0.72f;
    for (int y = y0; y <= y1; y++) {
        float dy = (float)y - cy, s2 = r2 - dy * dy;
        if (s2 < 0.0f) continue;
        float sp = sqrtf(s2);
        int x0 = (int)ceilf(cx - sp), x1 = (int)floorf(cx + sp);
        if (x0 < 0) x0 = 0; if (x1 >= EXOBOY_W) x1 = EXOBOY_W - 1;
        uint16_t * row = draw_dst + y * EXOBOY_W;
        float ly = -dy * 0.72f;
        for (int x = x0; x <= x1; x++) {
            float l = -((float)x - cx) * 0.69f + ly;
            if (l > th_hi)       row[x] = col_hi;
            else if (l > th_mid) row[x] = col_mid;
            else if (col_rim && l < th_rim) row[x] = col_rim;
            else                 row[x] = col_dark;
        }
    }
}

static void draw_capsule_4tone(Vec2 a, Vec2 b, float r0, float r1, uint16_t col_hi, uint16_t col_mid, uint16_t col_dark, uint16_t col_rim) {
    float max_r = (r0 > r1) ? r0 : r1;
    if (max_r <= 0.5f) return;
    float dx = b.x - a.x, dy = b.y - a.y, len2 = dx * dx + dy * dy;
    if (len2 < 0.001f) { draw_sphere_4tone(a.x, a.y, max_r, col_hi, col_mid, col_dark, col_rim); return; }
    float inv_len2 = 1.0f / len2, dr = r1 - r0;
    int x0 = (int)floorf(fminf(a.x, b.x) - max_r), x1 = (int)ceilf(fmaxf(a.x, b.x) + max_r);
    int y0 = (int)floorf(fminf(a.y, b.y) - max_r), y1 = (int)ceilf(fmaxf(a.y, b.y) + max_r);
    if (x0 < 0) x0 = 0; if (x1 >= EXOBOY_W) x1 = EXOBOY_W - 1;
    if (y0 < 0) y0 = 0; if (y1 >= EXOBOY_H) y1 = EXOBOY_H - 1;
    for (int y = y0; y <= y1; y++) {
        float py = (float)y - a.y, py_dy = py * dy;
        uint16_t * row = draw_dst + y * EXOBOY_W;
        for (int x = x0; x <= x1; x++) {
            float px = (float)x - a.x;
            float t  = clampf((px * dx + py_dy) * inv_len2, 0.0f, 1.0f);
            float ex = px - dx * t, ey = py - dy * t, r = r0 + dr * t;
            if (ex * ex + ey * ey <= r * r) {
                float l = -(ex * 0.69f + ey * 0.72f);
                if (l > r * 0.36f)                  row[x] = col_hi;
                else if (l > -r * 0.18f)            row[x] = col_mid;
                else if (col_rim && l < -r * 0.74f) row[x] = col_rim;
                else                                row[x] = col_dark;
            }
        }
    }
}

static inline Vec2 bilerp_quad(const Vec2 p[4], float u, float v) {
    float tx = p[0].x + (p[3].x - p[0].x) * u, ty = p[0].y + (p[3].y - p[0].y) * u;
    float bx = p[1].x + (p[2].x - p[1].x) * u, by = p[1].y + (p[2].y - p[1].y) * u;
    return { tx + (bx - tx) * v, ty + (by - ty) * v };
}

static void draw_quad_subrect(const Vec2 p[4], float u0, float v0, float u1, float v1, uint16_t col) {
    fill_convex_quad(bilerp_quad(p, u0, v0), bilerp_quad(p, u0, v1), bilerp_quad(p, u1, v1), bilerp_quad(p, u1, v0), col);
}

static void draw_spark_arc(int cx, int cy, int r, uint16_t col) {
    draw_line(cx - r, cy, cx + r, cy, col);
    draw_line(cx, cy - r, cx, cy + r, col);
    draw_line(cx - r + 1, cy - r + 1, cx + r - 1, cy + r - 1, col);
}

static void draw_bolt(int x, int y, uint16_t col) {
    draw_line_bold(x + 2, y - 6, x - 2, y, col);
    draw_line_bold(x - 2, y, x + 2, y, col);
    draw_line_bold(x + 2, y, x - 2, y + 6, col);
}

// =====================================================================
// SUBTITULO LLAMATIVO E INSTANTANEO EN EL PISO (MONTSERRAT 16, 38px)
// =====================================================================
static void set_speech(const char * txt, uint32_t hex_col, uint32_t dur_ms) {
    snprintf(speech_text, sizeof(speech_text), "%s", txt);
    speech_hex = hex_col; speech_until_ms = millis() + dur_ms; speech_dirty = true;
}

static void sync_subtitle_bar(uint32_t now_ms) {
    if (!eb_sub_box || !eb_sub_lbl) return;
    bool want_vis = (now_ms < speech_until_ms && speech_text[0] != '\0');
    if (want_vis) {
        if (speech_dirty) {
            speech_dirty = false;
            lv_label_set_text(eb_sub_lbl, speech_text);
            lv_obj_set_style_border_color(eb_sub_box, lv_color_hex(speech_hex), LV_PART_MAIN);
            if (eb_sub_bar) lv_obj_set_style_bg_color(eb_sub_bar, lv_color_hex(speech_hex), LV_PART_MAIN);
        }
        if (!sub_visible) { sub_visible = true; lv_obj_clear_flag(eb_sub_box, LV_OBJ_FLAG_HIDDEN); }
    } else if (sub_visible) {
        sub_visible = false; lv_obj_add_flag(eb_sub_box, LV_OBJ_FLAG_HIDDEN);
    }
}

static void announce_station_reading(ExoStation st) {
    char buf[44];
    int batt = constrain((int)real_batt_pct, 0, 100);
    if (st == EXO_ST_PWR) {
        if (is_charging)     { snprintf(buf, sizeof(buf), "Cargando: %d%%, todo bien.", batt); set_speech(buf, 0x38E8FF, 3600); }
        else if (batt <= 20) { snprintf(buf, sizeof(buf), "Bateria baja (%d%%). Cargame.", batt); set_speech(buf, 0xFF3333, 3800); }
        else                 { snprintf(buf, sizeof(buf), "Bateria al %d%%. Estable.", batt); set_speech(buf, 0x5BFF1A, 3400); }
    } else if (st == EXO_ST_OSC) {
        if (current_activity == 2)      { snprintf(buf, sizeof(buf), "Corriendo: %d pasos/min.", (int)kin_actual_bpm); set_speech(buf, 0xFFD624, 3400); }
        else if (current_activity == 1) { snprintf(buf, sizeof(buf), "Caminando: %d pasos/min.", (int)kin_actual_bpm); set_speech(buf, 0x5BFF1A, 3400); }
        else                            set_speech("Estas quieto. Sensor listo.", 0xFFB82E, 3400);
    } else if (st == EXO_ST_TEMP) {
        if (current_soc_temp >= 55.0f || thermal_throttle_active) { snprintf(buf, sizeof(buf), "Calor alto: %.1f C. Cuidado.", current_soc_temp); set_speech(buf, 0xFF3333, 3800); }
        else if (current_soc_temp >= 46.0f)                       { snprintf(buf, sizeof(buf), "Reloj tibio: %.1f C.", current_soc_temp); set_speech(buf, 0xFFD624, 3600); }
        else                                                      { snprintf(buf, sizeof(buf), "Temperatura normal: %.1f C.", current_soc_temp); set_speech(buf, 0x38E8FF, 3400); }
    } else if (st == EXO_ST_GNSS) {
        if (current_sats >= 4) { snprintf(buf, sizeof(buf), "GPS listo (%d). %lu pasos.", current_sats, (unsigned long)kin_daily_steps); set_speech(buf, 0x5BFF1A, 3600); }
        else                   { snprintf(buf, sizeof(buf), "Buscando GPS. %lu pasos.", (unsigned long)kin_daily_steps); set_speech(buf, 0x38E8FF, 3600); }
    } else if (st == EXO_ST_RF) {
        bool ble = net_ble_is_enabled(), wifi = net_wifi_is_connected(), lora = net_lora_is_enabled();
        if (wifi && lora)      set_speech("WiFi y LoRa encendidos.", 0xFF3333, 3400);
        else if (wifi)         set_speech(net_hotspot_is_app_linked() ? "WiFi conectado con la app." : "WiFi conectado y listo.", 0x5BFF1A, 3400);
        else if (lora && ble)  set_speech("Bluetooth y LoRa activos.", 0xFF3333, 3400);
        else if (lora)         set_speech("Radio LoRa 915 activo.", 0xFF3333, 3400);
        else if (ble)          set_speech(net_ble_is_linked() ? "Bluetooth conectado." : "Bluetooth buscando telefono.", 0x38E8FF, 3400);
        else                   set_speech("Todos los radios apagados.", 0x90A8B8, 3200);
    }
}

// =====================================================================
// SALA DE CONTROL 372x200 (CACHE PSRAM + PANEL LINTERNA GRANDE)
// =====================================================================
static void update_oscilloscope(uint32_t now_ms, bool step_pulse) {
    if (step_pulse) osc_spike = 1.0f;
    if (now_ms - osc_sample_ms < 25) return;
    osc_sample_ms = now_ms;
    float hum = sinf(anim_t * 10.5f) * 2.5f + cosf(anim_t * 23.0f) * 1.1f;
    float imu = kin_lin_x_g * 14.0f;
    float spk = osc_spike * ((osc_head & 1) ? 14.0f : -14.0f);
    osc_spike *= 0.68f;
    osc_buf[osc_head] = (int8_t)roundf(clampf(hum + imu + spk, -16.0f, 16.0f));
    osc_head = (uint8_t)((osc_head + 1) % OSC_N);
}

static void draw_room_static_layer(bool red_alert, int sx_off, int sy_off, int slide) {
    uint16_t wall_bg  = red_alert ? rgb565(0x140608) : rgb565(0x04070B);
    uint16_t grid_col = red_alert ? rgb565(0x3D1216) : rgb565(0x0D1821);
    uint16_t pan_bg   = rgb565(0x091016);
    uint16_t pan_hdr  = rgb565(0x101B24);
    uint16_t pan_bdr  = rgb565(0x1B2B38);

    fill_rect(0, 0, EXOBOY_W, 6, 0x0000);
    fill_rect(0, 6, EXOBOY_W, 130, wall_bg);
    fill_rect(0, 136, EXOBOY_W, 64, rgb565(0x030508));
    fill_rect(0, 135, EXOBOY_W, 2, red_alert ? rgb565(0x5A161A) : rgb565(0x162430));

    for (int i = -4; i <= 4; i++) draw_line(186 + i * 38 + sx_off, 137, 186 + i * 68 + sx_off, 199, grid_col);
    draw_line(0, 155, EXOBOY_W - 1, 155, grid_col);
    draw_line(0, 177, EXOBOY_W - 1, 177, rgb565(0x080F16));

    // 1) BATERIA (X: 10..76)
    int px = 10 - slide + sx_off, py = 18 + sy_off;
    fill_rect(px, py, 66, 116, pan_bg);
    fill_rect(px, py, 66, 10,  pan_hdr);
    draw_rect_outline(px, py, 66, 116, pan_bdr);
    fill_rect(px + 4, py + 14, 58, 18, rgb565(0x03070A));
    draw_rect_outline(px + 4, py + 14, 58, 18, rgb565(0x152530));

    // 2) ACTIVIDAD (X: 80..126)
    int ox = 80 - slide + sx_off, oy = 26 + sy_off;
    fill_rect(ox, oy, 46, 108, pan_bg);
    fill_rect(ox, oy, 46, 10,  pan_hdr);
    draw_rect_outline(ox, oy, 46, 108, pan_bdr);
    draw_text_4x5(ox + 1, oy + 3, "ACTIVIDAD", rgb565(0x6D8699));
    draw_rect_outline(ox + 2, oy + 13, 42, 46, rgb565(0x143028));
    fill_circle((float)(ox + 11), (float)(oy + 71), 4.5f, rgb565(0x324454));
    fill_circle((float)(ox + 25), (float)(oy + 71), 4.5f, rgb565(0x324454));
    fill_rect(ox + 35, oy + 73, 7, 5, rgb565(0x182733));
    for (int k = 0; k < 5; k++) draw_line(ox + 5, oy + 85 + k * 4, ox + 40, oy + 85 + k * 4, rgb565(0x131E29));

    // 3) CALOR (X: 130..160)
    int tx = 130 - (slide / 2) + sx_off, ty = 18 + sy_off;
    fill_rect(tx, ty, 30, 116, pan_bg);
    fill_rect(tx, ty, 30, 10,  pan_hdr);
    draw_rect_outline(tx, ty, 30, 116, pan_bdr);
    draw_text_4x5(tx + 3, ty + 3, "CALOR", rgb565(0x6D8699));
    draw_rect_outline(tx + 5, ty + 15, 8, 68, rgb565(0x253745));

    // 4) LINTERNA GRANDE (X: 212..256, Y: 24..134 -> sin Centinela, mucho mas facil de tocar)
    int bx = 212 + (slide / 2) + sx_off, by = 24 + sy_off;
    fill_rect(bx, by, 44, 110, pan_bg);
    fill_rect(bx, by, 44, 10,  pan_hdr);
    draw_rect_outline(bx, by, 44, 110, rgb565(0x364E3C));
    draw_text_4x5(bx + 3, by + 3, "LINTERNA", rgb565(0xF2FF00));
    fill_rect(bx + 6, by + 44, 15, 14, rgb565(0x3B4D5C));
    fill_rect(bx + 21, by + 41, 4, 20, rgb565(0xF2FF00));
    fill_triangle_2d({ (float)(bx + 25), (float)(by + 44) }, { (float)(bx + 25), (float)(by + 58) }, { (float)(bx + 41), (float)(by + 68) }, rgb565(0x292E0B));
    fill_triangle_2d({ (float)(bx + 25), (float)(by + 44) }, { (float)(bx + 41), (float)(by + 34) }, { (float)(bx + 41), (float)(by + 68) }, rgb565(0x292E0B));
    draw_text_4x5(bx + 10, by + 82, "TOCAR", rgb565(0x88A2B5));
    draw_text_4x5(bx + 5,  by + 96, "HOLD:HRR", rgb565(0x52697A));

    // 5) GPS/PASOS (X: 260..310)
    int gx = 260 + slide + sx_off, gy = 18 + sy_off;
    fill_rect(gx, gy, 50, 116, pan_bg);
    fill_rect(gx, gy, 50, 10,  pan_hdr);
    draw_rect_outline(gx, gy, 50, 116, pan_bdr);
    draw_text_4x5(gx + 3, gy + 3, "GPS/PASOS", rgb565(0x6D8699));
    fill_rect(gx + 3, gy + 60, 44, 50, rgb565(0x03080C));
    draw_rect_outline(gx + 3, gy + 60, 44, 50, rgb565(0x14242E));
    draw_text_4x5(gx + 7, gy + 65, "PASOS", rgb565(0x546E80));

    // 6) RADIOS (X: 314..364)
    int rx = 314 + slide + sx_off, ry = 26 + sy_off;
    draw_line(rx + 32, ry, rx + 32, ry - 15, rgb565(0x607587));
    draw_line(rx + 33, ry, rx + 33, ry - 9,  rgb565(0x364754));
    fill_rect(rx, ry, 50, 108, pan_bg);
    fill_rect(rx, ry, 50, 10,  pan_hdr);
    draw_rect_outline(rx, ry, 50, 108, pan_bdr);
    draw_text_4x5(rx + 4, ry + 3, "RADIOS", rgb565(0x6D8699));
    const char * rlbl[4] = { "BT", "WF", "LR", "AP" };
    for (int i = 0; i < 4; i++) draw_text_4x5(rx + 3 + (i % 2) * 23, ry + 19 + (i / 2) * 18, rlbl[i], rgb565(0x667E91));
    draw_rect_outline(rx + 3, ry + 57, 44, 44, rgb565(0x162633));
}

static void draw_room_dynamic_layer(ExoState st, uint32_t now_ms, int sx_off, int sy_off, int slide) {
    bool red_alert = (st == ST_SHOCK || current_soc_temp >= 55.0f);
    bool blink_al  = ((now_ms / 240) & 1U) != 0;

    uint16_t bcol = rgb565(0x9E6F1A);
    if (red_alert)                      bcol = blink_al ? rgb565(0xFF2828) : rgb565(0x630F0F);
    else if (current_soc_temp >= 46.0f) bcol = rgb565(0xFFD624);
    else if (is_charging)               bcol = rgb565(0x38E8FF);
    fill_rect(170 + sx_off, 11 + sy_off, 32, 4, bcol);

    // 1) BATERIA dinamica
    {
        int px = 10 - slide + sx_off, py = 18 + sy_off;
        int batt = constrain((int)real_batt_pct, 0, 100);
        int lit  = (batt + 5) / 10;
        bool sel = (active_station == EXO_ST_PWR);
        uint16_t p_col = is_charging ? rgb565(0x38E8FF) : (batt <= 20 ? rgb565(0xFF2B2B) : (batt <= 50 ? rgb565(0xFFD624) : rgb565(0x5BFF1A)));

        if (sel) draw_rect_outline(px, py, 66, 116, p_col);
        draw_text_4x5(px + 4, py + 3, is_charging ? "CARGANDO" : "BATERIA", sel ? p_col : rgb565(0x88A2B5));

        char pbuf[10];
        if (is_charging) snprintf(pbuf, sizeof(pbuf), "+%02d%%", batt);
        else             snprintf(pbuf, sizeof(pbuf), "%3d%%", batt);
        draw_text_2x(px + 13, py + 18, pbuf, p_col);

        int sweep = is_charging ? ((int)(now_ms / 180) % 10) : -1;
        for (int i = 0; i < 10; i++) {
            int cx = px + 6 + (i % 2) * 28, cy = py + 98 - (i / 2) * 15;
            bool on = (i < lit);
            fill_rect(cx, cy, 26, 11, (i == sweep) ? rgb565(0xFFFFFF) : (on ? p_col : rgb565(0x101A21)));
            draw_rect_outline(cx, cy, 26, 11, on ? p_col : rgb565(0x1B2933));
        }
    }

    // 2) ACTIVIDAD dinamica
    {
        int ox = 80 - slide + sx_off, oy = 26 + sy_off;
        if (active_station == EXO_ST_OSC) draw_rect_outline(ox, oy, 46, 108, rgb565(0xFFB82E));

        int sx = ox + 3, sy = oy + 14;
        fill_rect(sx, sy, 40, 44, rgb565(0x03100C));
        draw_line(sx, sy + 22, sx + 39, sy + 22, rgb565(0x09241C));
        draw_line(sx + 20, sy, sx + 20, sy + 43, rgb565(0x09241C));

        uint16_t wcol = (st == ST_SHOCK) ? rgb565(0xFF3333) : ((current_activity == 2) ? rgb565(0xFFD624) : rgb565(0x5BFF1A));
        int py_prev = sy + 22 - osc_buf[osc_head];
        for (int i = 1; i < OSC_N; i++) {
            int py = sy + 22 - osc_buf[(osc_head + i) % OSC_N];
            draw_line(sx + i - 1, py_prev, sx + i, py, wcol);
            py_prev = py;
        }
        fill_rect(ox + 35, oy + 66, 7, 5, wcol);
    }

    // 3) CALOR dinamico
    {
        int tx = 130 - (slide / 2) + sx_off, ty = 18 + sy_off;
        uint16_t tcol = (current_soc_temp >= 55.0f) ? rgb565(0xFF2B2B) : ((current_soc_temp >= 46.0f) ? rgb565(0xFFD624) : rgb565(0x38E8FF));
        if (active_station == EXO_ST_TEMP) draw_rect_outline(tx, ty, 30, 116, tcol);

        int tube_x = tx + 6, tube_y = ty + 16, tube_h = 66;
        fill_rect(tube_x, tube_y, 6, tube_h, rgb565(0x04090D));
        float tf = clampf((current_soc_temp - 25.0f) / 40.0f, 0.08f, 1.0f);
        int fh = (int)roundf(tf * (float)tube_h);
        fill_rect(tube_x + 1, tube_y + tube_h - fh, 4, fh, tcol);
        fill_circle((float)(tube_x + 3), (float)(tube_y + tube_h + 5), 4.4f, tcol);

        for (int r = 0; r < 2; r++) {
            int rh = 18 + (int)roundf(tf * 36.0f) - (r == 1 ? 5 : 0);
            fill_rect(tx + 18 + r * 5, ty + 80 - rh, 3, rh, (current_soc_temp >= 46.0f) ? tcol : rgb565(0x1A3E4D));
        }
        char tbuf[10];
        snprintf(tbuf, sizeof(tbuf), "%02d^C", (int)roundf(current_soc_temp));
        draw_text_4x5(tx + 4, ty + 102, tbuf, tcol);
    }

    // 5) GPS/PASOS dinamico
    {
        int gx = 260 + slide + sx_off, gy = 18 + sy_off;
        uint16_t sat_col = (current_sats >= 4) ? rgb565(0x5BFF1A) : rgb565(0x38E8FF);
        if (active_station == EXO_ST_GNSS) draw_rect_outline(gx, gy, 50, 116, sat_col);

        int rcx = gx + 25, rcy = gy + 34, rr = 18;
        fill_circle((float)rcx, (float)rcy, (float)rr, rgb565(0x030F09));
        draw_circle_outline(rcx, rcy, rr, rgb565(0x173D2A));
        draw_circle_outline(rcx, rcy, 10, rgb565(0x0F261B));
        draw_line(rcx - rr + 1, rcy, rcx + rr - 1, rcy, rgb565(0x0C2117));
        draw_line(rcx, rcy - rr + 1, rcx, rcy + rr - 1, rgb565(0x0C2117));

        float sw_a = anim_t * 2.1f;
        draw_line(rcx, rcy, rcx + (int)roundf(cosf(sw_a) * (float)(rr - 1)), rcy + (int)roundf(sinf(sw_a) * (float)(rr - 1)), sat_col);

        int n_blips = (current_sats > 8) ? 8 : current_sats;
        for (int i = 0; i < n_blips; i++) {
            float ba = (float)i * 0.85f + anim_t * 0.12f, br = (i & 1) ? 13.0f : 7.0f;
            int bx = rcx + (int)roundf(cosf(ba) * br), by = rcy + (int)roundf(sinf(ba) * br);
            put_px(bx, by, rgb565(0xEBFFE4)); put_px(bx + 1, by, sat_col);
        }

        char sbuf[14], kbuf[14];
        snprintf(sbuf, sizeof(sbuf), "%04lu", (unsigned long)(kin_daily_steps % 100000UL));
        snprintf(kbuf, sizeof(kbuf), "%.1f KM", kin_daily_distance_m / 1000.0f);
        draw_text_4x5(gx + 7, gy + 78, sbuf, rgb565(0x5BFF1A));
        draw_text_4x5(gx + 7, gy + 94, kbuf, rgb565(0xEBFFE4));
    }

    // 6) RADIOS dinamico
    {
        int rx = 314 + slide + sx_off, ry = 26 + sy_off;
        bool ble = net_ble_is_enabled(), wifi = net_wifi_is_connected(), lora = net_lora_is_enabled();
        bool any = ble || wifi || lora;
        uint16_t rf_col = lora ? rgb565(0xFF3333) : (wifi ? rgb565(0x5BFF1A) : (ble ? rgb565(0x38E8FF) : rgb565(0x637A8C)));
        if (active_station == EXO_ST_RF) draw_rect_outline(rx, ry, 50, 108, rf_col);

        int ant_x = rx + 32;
        fill_circle((float)ant_x, (float)(ry - 16), 2.3f, any ? rf_col : rgb565(0x4A5E6E));
        if (any) {
            for (int w = 0; w < 2; w++) {
                float p = fmodf(anim_t * 1.6f + (float)w * 0.5f, 1.0f), r = 4.0f + p * 11.0f;
                uint16_t wc = (p > 0.72f) ? rgb565(0x163842) : rf_col;
                for (int deg = -45; deg <= 45; deg += 15) {
                    float rad = (float)deg * 0.017453f;
                    put_px(ant_x + (int)roundf(cosf(rad) * r), (ry - 16) + (int)roundf(sinf(rad) * r), wc);
                    put_px(ant_x - (int)roundf(cosf(rad) * r), (ry - 16) + (int)roundf(sinf(rad) * r), wc);
                }
            }
        }

        bool     ron[4]  = { ble, wifi, lora, wifi };
        uint16_t rcol[4] = { rgb565(0x38E8FF), rgb565(0x5BFF1A), rgb565(0xFF3333), rgb565(0xF2FF00) };
        for (int i = 0; i < 4; i++) {
            int lx = rx + 14 + (i % 2) * 23, ly = ry + 18 + (i / 2) * 18;
            fill_rect(lx, ly, 8, 7, ron[i] ? rcol[i] : rgb565(0x141F29));
        }

        fill_rect(rx + 4, ry + 58, 42, 42, rgb565(0x040A0F));
        for (int b = 0; b < 8; b++) {
            int bh = any ? (6 + (int)(fabsf(sinf(anim_t * (5.0f + (float)b * 1.6f) + (float)b)) * 32.0f)) : 4;
            fill_rect(rx + 6 + b * 5, ry + 99 - bh, 3, bh, any ? rf_col : rgb565(0x192733));
        }
    }
}

static void draw_control_room(ExoState st, uint32_t now_ms) {
    bool red_alert = (st == ST_SHOCK || current_soc_temp >= 55.0f);
    bool dynamic_cam = (room_slide > 0.02f || fabsf(cam_shake_x) > 0.25f || fabsf(cam_shake_y) > 0.25f || eb_bg == NULL);

    if (!dynamic_cam) {
        if (!bg_valid || bg_alert != red_alert) {
            draw_dst = eb_bg;
            draw_room_static_layer(red_alert, 0, 0, 0);
            draw_dst = eb_fb;
            bg_valid = true;
            bg_alert = red_alert;
        }
        memcpy(eb_fb, eb_bg, (size_t)EXOBOY_W * EXOBOY_H * 2);
        draw_room_dynamic_layer(st, now_ms, 0, 0, 0);
        return;
    }

    draw_dst = eb_fb;
    int sx_off = (int)roundf(cam_shake_x), sy_off = (int)roundf(cam_shake_y);
    int slide  = (int)roundf(room_slide * 240.0f);

    if (room_slide > 0.35f) {
        uint16_t grid_col = red_alert ? rgb565(0x3D1216) : rgb565(0x111E28);
        fill_rect(0, 0, EXOBOY_W, 6, 0x0000);
        fill_rect(0, 6, EXOBOY_W, 130, rgb565(0x05080C));
        fill_rect(0, 136, EXOBOY_W, 64, rgb565(0x030508));
        fill_rect(0, 135, EXOBOY_W, 2, rgb565(0x1B2C3A));
        int scroll = (int)fmodf(anim_t * ((st == ST_RUN) ? 195.0f : 96.0f), 36.0f);
        for (int x = -scroll; x < EXOBOY_W + 36; x += 36) draw_line(x + 18, 137, x - 20, 199, grid_col);
        draw_line(0, 156, EXOBOY_W - 1, 156, grid_col);
        draw_line(0, 178, EXOBOY_W - 1, 178, rgb565(0x163810));
        if (room_slide > 0.92f) return;
    } else {
        draw_room_static_layer(red_alert, sx_off, sy_off, slide);
    }
    draw_room_dynamic_layer(st, now_ms, sx_off, sy_off, slide);
}

// =====================================================================
// ENCOLADORES 3D (SILLA + ARMADURA + MOCHILA CON CILINDROS + EXTREMIDADES)
// =====================================================================
static void push_capsule3d(Vec3 a, Vec3 b, float r0, float r1, const Mat3 & mat, uint16_t rim_col, float z_bias = 0.0f) {
    if (cmd_n >= MAX_CMDS) return;
    Proj pa = project3d(a), pb = project3d(b);
    float zm = 0.5f * (pa.z + pb.z);
    bool is_far = (zm < -3.0f);
    cmd_q[cmd_n++] = { CMD_CAPSULE, zm + z_bias, { { pa.sx, pa.sy }, { pb.sx, pb.sy }, {}, {} }, r0 * pa.sc, r1 * pb.sc,
                       is_far ? mat.mid : mat.hi, is_far ? mat.far_mid : mat.mid, is_far ? mat.far_dark : mat.dark, rim_col, (uint8_t)(is_far ? 1 : 0) };
}

static void push_sphere3d(Vec3 pos, float r, const Mat3 & mat, uint16_t rim_col, float z_bias = 0.0f) {
    if (cmd_n >= MAX_CMDS) return;
    Proj p = project3d(pos);
    bool is_far = (p.z < -3.0f);
    cmd_q[cmd_n++] = { CMD_SPHERE, p.z + z_bias, { { p.sx, p.sy }, {}, {}, {} }, r * p.sc, 0.0f,
                       is_far ? mat.mid : mat.hi, is_far ? mat.far_mid : mat.mid, is_far ? mat.far_dark : mat.dark, rim_col, (uint8_t)(is_far ? 1 : 0) };
}

static void push_solid_quad(Vec3 w0, Vec3 w1, Vec3 w2, Vec3 w3, uint16_t fill_col, float z_bias = 0.0f) {
    if (cmd_n >= MAX_CMDS) return;
    Proj p0 = project3d(w0), p1 = project3d(w1), p2 = project3d(w2), p3 = project3d(w3);
    cmd_q[cmd_n++] = { CMD_QUAD, 0.25f * (p0.z + p1.z + p2.z + p3.z) + z_bias,
                       { { p0.sx, p0.sy }, { p1.sx, p1.sy }, { p2.sx, p2.sy }, { p3.sx, p3.sy } }, 0, 0, fill_col, fill_col, 0, 0, 0 };
}

static void push_office_chair_3d(const OperatorMats & mats) {
    if (room_slide > 0.85f) return;
    float cx = -room_slide * 180.0f, cz = -2.5f;
    push_capsule3d({ cx - 10.5f, 1.8f, cz + 4.0f }, { cx + 10.5f, 1.8f, cz - 4.0f }, 1.6f, 1.6f, mats.chair_metal, 0, -5.0f);
    push_capsule3d({ cx - 10.5f, 1.8f, cz - 4.0f }, { cx + 10.5f, 1.8f, cz + 4.0f }, 1.6f, 1.6f, mats.chair_metal, 0, -5.0f);
    push_capsule3d({ cx, 2.0f, cz }, { cx, 19.0f, cz }, 2.2f, 1.9f, mats.chair_metal, 0, -4.5f);
    push_solid_quad({ cx - 9.5f, 20.5f, cz + 6.5f }, { cx - 9.5f, 17.8f, cz + 6.5f }, { cx + 9.5f, 17.8f, cz + 6.5f }, { cx + 9.5f, 20.5f, cz + 6.5f }, rgb565(0x1C252E), -2.5f);
    push_solid_quad({ cx - 9.5f, 20.5f, cz - 6.5f }, { cx - 9.5f, 20.5f, cz + 6.5f }, { cx + 9.5f, 20.5f, cz + 6.5f }, { cx + 9.5f, 20.5f, cz - 6.5f }, rgb565(0x2A3642), -3.5f);
    push_capsule3d({ cx, 18.5f, cz - 6.0f }, { cx, 31.0f, cz - 9.2f }, 1.7f, 1.5f, mats.chair_metal, 0, -6.0f);
    push_solid_quad({ cx - 9.0f, 43.0f, cz - 9.5f }, { cx - 8.5f, 24.0f, cz - 9.0f }, { cx + 8.5f, 24.0f, cz - 9.0f }, { cx + 9.0f, 43.0f, cz - 9.5f }, rgb565(0x232F3B), -5.0f);
}

static void push_vest_face(Vec3 w0, Vec3 w1, Vec3 w2, Vec3 w3, const OperatorMats & m, uint8_t flags, float z_bias = 0.0f) {
    if (cmd_n >= MAX_CMDS) return;
    Proj p0 = project3d(w0), p1 = project3d(w1), p2 = project3d(w2), p3 = project3d(w3);
    if ((p1.sx - p0.sx) * (p2.sy - p0.sy) - (p1.sy - p0.sy) * (p2.sx - p0.sx) >= -0.4f) return;
    Vec3 n = v3_norm(v3_cross(v3_sub(w1, w0), v3_sub(w2, w0)));
    float ndotl = v3_dot(n, v3_norm({ -0.45f, 0.58f, 0.68f }));
    uint16_t body = (ndotl > 0.62f) ? m.vest_hi : ((ndotl > 0.28f) ? m.vest_lit : ((ndotl > -0.05f) ? m.vest_mid : m.vest_dark));
    cmd_q[cmd_n++] = { CMD_QUAD, 0.25f * (p0.z + p1.z + p2.z + p3.z) + z_bias,
                       { { p0.sx, p0.sy }, { p1.sx, p1.sy }, { p2.sx, p2.sy }, { p3.sx, p3.sy } }, 0, 0,
                       m.vest_seam, body, m.pouch_lit, m.core_mid, flags };
}

static void push_torso_segment(Vec3 bot_c, Vec3 top_c, float cy_b, float sy_b, float cy_t, float sy_t,
                               float wb, float db, float wt, float dt, const OperatorMats & m, bool is_upper) {
    auto pb = [&](float lx, float lz) { return v3_add(bot_c, rot_y({ lx, 0.0f, lz }, cy_b, sy_b)); };
    auto pt = [&](float lx, float lz) { return v3_add(top_c, rot_y({ lx, 0.0f, lz }, cy_t, sy_t)); };
    Vec3 ftl = pt(-wt, +dt), ftr = pt(+wt, +dt), fbl = pb(-wb, +db), fbr = pb(+wb, +db);
    Vec3 btl = pt(-wt, -dt), btr = pt(+wt, -dt), bbl = pb(-wb, -db), bbr = pb(+wb, -db);
    push_vest_face(ftl, fbl, fbr, ftr, m, is_upper ? 2 : 32);
    push_vest_face(btr, bbr, bbl, btl, m, is_upper ? 16 : 64);
    push_vest_face(ftr, fbr, bbr, btr, m, is_upper ? 0 : 8);
    push_vest_face(btl, bbl, fbl, ftl, m, is_upper ? 0 : 8);
    if (is_upper) push_vest_face(btl, ftl, ftr, btr, m, 0);
}

static void push_back_pack(Vec3 chest_c, float cy, float sy, const OperatorMats & m) {
    auto pt = [&](float lx, float ly, float lz) { return v3_add(chest_c, rot_y({ lx, ly, lz }, cy, sy)); };
    Vec3 btl = pt(-5.8f, -1.2f, -9.6f), btr = pt(+5.8f, -1.2f, -9.6f);
    Vec3 bbl = pt(-5.4f, -14.8f, -9.2f), bbr = pt(+5.4f, -14.8f, -9.2f);
    Vec3 ftl = pt(-5.8f, -1.2f, -5.4f), ftr = pt(+5.8f, -1.2f, -5.4f);
    Vec3 fbl = pt(-5.4f, -14.8f, -5.4f), fbr = pt(+5.4f, -14.8f, -5.4f);
    push_vest_face(btr, bbr, bbl, btl, m, 16, 0.2f);
    push_vest_face(ftr, fbr, bbr, btr, m, 0,  0.1f);
    push_vest_face(btl, bbl, fbl, ftl, m, 0,  0.1f);
    push_vest_face(btl, ftl, ftr, btr, m, 0,  0.1f);
    push_capsule3d(pt(-6.6f, -3.0f, -8.2f), pt(-6.4f, -13.2f, -8.0f), 2.1f, 2.0f, m.canister, m.rim_tint, 0.25f);
    push_capsule3d(pt(+6.6f, -3.0f, -8.2f), pt(+6.4f, -13.2f, -8.0f), 2.1f, 2.0f, m.canister, m.rim_tint, 0.25f);
}

// =====================================================================
// CABEZA "MINI-JARVIS" CON VISOR AMPLIADO Y NUCLEO VIVO
// =====================================================================
struct HeadRenderData {
    Vec3 center;
    float cy, sy, cp, sp, cr, sr;
    ExoState st;
    bool talking, skeptical;
    OperatorMats mats;
};
static HeadRenderData g_head_data;

static void draw_operator_head_3d(const HeadRenderData & h) {
    const float RX = 9.5f, RZ = 9.7f;
    auto hvec = [&](Vec3 loc) { return rot_head(loc, h.cy, h.sy, h.cp, h.sp, h.cr, h.sr); };
    auto hp   = [&](Vec3 loc) { return project3d(v3_add(h.center, hvec(loc))); };

    Proj p_cran = hp({ 0.0f, 0.2f, 0.0f });
    draw_sphere_4tone(p_cran.sx, p_cran.sy, (RX - 0.3f) * p_cran.sc, h.mats.suit.mid, h.mats.suit.dark, h.mats.suit.far_dark, h.mats.rim_tint);

    Vec3 ldir = v3_norm({ -0.45f, 0.62f, 0.65f });
    auto shade_helm = [&](Vec3 w0, Vec3 w1, Vec3 w2) -> uint16_t {
        float d = v3_dot(v3_norm(v3_cross(v3_sub(w1, w0), v3_sub(w2, w0))), ldir);
        return (d > 0.62f) ? h.mats.helm_hi : ((d > 0.25f) ? h.mats.helm_lit : ((d > -0.10f) ? h.mats.helm_mid : h.mats.helm_dark));
    };

    static constexpr int NSEG = 10;
    const float ry[3] = { 2.4f, 7.6f, 11.0f }, rr[3] = { 10.6f, 9.6f, 5.9f };
    Vec3 rw[3][NSEG]; Proj rp[3][NSEG];
    for (int k = 0; k < 3; k++) {
        for (int i = 0; i < NSEG; i++) {
            float az = (float)i * (6.283185f / (float)NSEG);
            rw[k][i] = v3_add(h.center, hvec({ sinf(az) * rr[k], ry[k], cosf(az) * rr[k] }));
            rp[k][i] = project3d(rw[k][i]);
        }
    }
    Vec3 apex_w = v3_add(h.center, hvec({ 0.0f, 12.2f, 0.0f }));
    Proj apex_p = project3d(apex_w);

    for (int k = 0; k < 2; k++) {
        for (int i = 0; i < NSEG; i++) {
            int j = (i + 1) % NSEG;
            Proj p0 = rp[k + 1][i], p1 = rp[k][i], p2 = rp[k][j], p3 = rp[k + 1][j];
            if ((p1.sx - p0.sx) * (p2.sy - p0.sy) - (p1.sy - p0.sy) * (p2.sx - p0.sx) < -0.2f) {
                fill_convex_quad({ p0.sx, p0.sy }, { p1.sx, p1.sy }, { p2.sx, p2.sy }, { p3.sx, p3.sy }, shade_helm(rw[k + 1][i], rw[k][i], rw[k][j]));
            }
        }
    }
    for (int i = 0; i < NSEG; i++) {
        int j = (i + 1) % NSEG;
        Proj p1 = rp[2][i], p2 = rp[2][j];
        if ((p1.sx - apex_p.sx) * (p2.sy - apex_p.sy) - (p1.sy - apex_p.sy) * (p2.sx - apex_p.sx) < -0.2f) {
            fill_triangle_2d({ apex_p.sx, apex_p.sy }, { p1.sx, p1.sy }, { p2.sx, p2.sy }, shade_helm(apex_w, rw[2][i], rw[2][j]));
        }
    }

    Proj pc = project3d(h.center);
    Proj c0 = hp({ -1.3f, 8.2f, 8.8f }), c1 = hp({ -1.3f, 12.0f, 0.0f }), c2 = hp({ +1.3f, 12.0f, 0.0f }), c3 = hp({ +1.3f, 8.2f, 8.8f });
    if (0.25f * (c0.z + c1.z + c2.z + c3.z) > pc.z - 2.0f) {
        fill_convex_quad({ c0.sx, c0.sy }, { c1.sx, c1.sy }, { c2.sx, c2.sy }, { c3.sx, c3.sy }, h.mats.helm_hi);
    }
    if (hvec({ 0.0f, 1.5f, -RZ }).z > 1.0f) {
        Proj r0 = hp({ -5.8f, 3.8f, -8.8f }), r1 = hp({ -5.2f, -3.0f, -9.2f });
        Proj r2 = hp({ +5.2f, -3.0f, -9.2f }), r3 = hp({ +5.8f, 3.8f, -8.8f });
        fill_convex_quad({ r0.sx, r0.sy }, { r1.sx, r1.sy }, { r2.sx, r2.sy }, { r3.sx, r3.sy }, h.mats.helm_dark);
        Proj la = hp({ -3.8f, 0.8f, -9.6f }), lb = hp({ +3.8f, 0.8f, -9.6f });
        draw_line_bold((int)roundf(la.sx), (int)roundf(la.sy), (int)roundf(lb.sx), (int)roundf(lb.sy), h.mats.core_mid);
    }

    // Visor panoramico oscuro ampliado + nucleo energetico Jarvis mas legible
    if (hvec({ 0.0f, 0.4f, RZ }).z > 1.2f) {
        Proj vt0 = hp({ -8.0f, 3.6f, 6.4f }), vt1 = hp({ -6.8f, -2.9f, 7.6f });
        Proj vt2 = hp({ +6.8f, -2.9f, 7.6f }), vt3 = hp({ +8.0f, 3.6f, 6.4f });
        fill_convex_quad({ vt0.sx, vt0.sy }, { vt1.sx, vt1.sy }, { vt2.sx, vt2.sy }, { vt3.sx, vt3.sy }, h.mats.glass_bg);
        draw_line((int)roundf(vt0.sx), (int)roundf(vt0.sy), (int)roundf(vt3.sx), (int)roundf(vt3.sy), h.mats.glass_rim);
        draw_line((int)roundf(vt0.sx), (int)roundf(vt0.sy), (int)roundf(vt1.sx), (int)roundf(vt1.sy), h.mats.helm_rim);
        draw_line((int)roundf(vt3.sx), (int)roundf(vt3.sy), (int)roundf(vt2.sx), (int)roundf(vt2.sy), h.mats.helm_rim);

        if (h.st == ST_SHOCK || h.st == ST_DAZED) {
            for (int k = 0; k < 4; k++) {
                float sx = -4.6f + (float)k * 3.0f, sy = sinf(anim_t * 32.0f + (float)k * 2.1f) * 2.5f;
                Proj pa = hp({ sx, sy, 9.7f }), pb = hp({ sx + 2.2f, -sy * 0.8f, 9.7f });
                draw_line_bold((int)roundf(pa.sx), (int)roundf(pa.sy), (int)roundf(pb.sx), (int)roundf(pb.sy), (k & 1) ? h.mats.core_hi : h.mats.core_mid);
            }
        } else if (h.st == ST_SLEEP) {
            Proj la = hp({ -4.5f, 0.1f, 9.5f }), lb = hp({ +4.5f, 0.1f, 9.5f });
            draw_line((int)roundf(la.sx), (int)roundf(la.sy), (int)roundf(lb.sx), (int)roundf(lb.sy), h.mats.core_mid);
        } else if (h.talking) {
            for (int b = -2; b <= 2; b++) {
                float amp = 1.4f + fabsf(sinf(anim_t * (14.0f + (float)(b + 2) * 3.1f) + (float)b)) * (b == 0 ? 2.5f : 1.8f);
                Proj ba = hp({ (float)b * 2.3f, 0.4f + amp, 9.6f }), bb = hp({ (float)b * 2.3f, 0.4f - amp, 9.6f });
                draw_line_bold((int)roundf(ba.sx), (int)roundf(ba.sy), (int)roundf(bb.sx), (int)roundf(bb.sy), (b == 0) ? h.mats.core_hi : h.mats.core_mid);
            }
        } else if (h.st == ST_INSPECT || h.st == ST_SELF_CHARGE) {
            float scan_x = sinf(anim_t * ((h.st == ST_SELF_CHARGE) ? 2.8f : 5.5f)) * 4.8f;
            Proj la = hp({ -5.6f, 0.5f, 9.5f }), lb = hp({ +5.6f, 0.5f, 9.5f });
            draw_line((int)roundf(la.sx), (int)roundf(la.sy), (int)roundf(lb.sx), (int)roundf(lb.sy), h.mats.core_dim);
            Proj ps = hp({ scan_x, 0.5f, 9.7f });
            fill_ellipse(ps.sx, ps.sy, 2.5f * ps.sc, 1.7f * ps.sc, h.mats.core_mid);
            fill_circle(ps.sx, ps.sy, 1.1f * ps.sc, h.mats.core_hi);
        } else if (h.st == ST_REPAIR) {
            bool flash = ((millis() / 70) % 3) == 0;
            Proj pm = hp({ 0.0f, 0.3f, 9.6f });
            fill_ellipse(pm.sx, pm.sy, 5.2f * pm.sc, 2.3f * pm.sc, flash ? rgb565(0x88E8FF) : h.mats.core_dim);
            Proj la = hp({ -5.0f, 0.3f, 9.6f }), lb = hp({ +5.0f, 0.3f, 9.6f });
            draw_line_bold((int)roundf(la.sx), (int)roundf(la.sy), (int)roundf(lb.sx), (int)roundf(lb.sy), flash ? rgb565(0xFFFFFF) : h.mats.core_mid);
        } else if (h.st == ST_GAMING) {
            float gx = sinf(anim_t * 4.4f) * 3.0f;
            Proj pg = hp({ gx, 0.2f, 9.6f });
            fill_ellipse(pg.sx, pg.sy, 4.0f * pg.sc, 1.9f * pg.sc, h.mats.core_dim);
            fill_ellipse(pg.sx, pg.sy, 2.0f * pg.sc, 1.2f * pg.sc, h.mats.core_hi);
        } else if (h.st == ST_ANNOYED) {
            Proj vl = hp({ -5.0f, 1.3f, 9.5f }), vm = hp({ 0.0f, -0.4f, 9.7f }), vr = hp({ +5.0f, 1.3f, 9.5f });
            draw_line_bold((int)roundf(vl.sx), (int)roundf(vl.sy), (int)roundf(vm.sx), (int)roundf(vm.sy), h.mats.core_mid);
            draw_line_bold((int)roundf(vm.sx), (int)roundf(vm.sy), (int)roundf(vr.sx), (int)roundf(vr.sy), h.mats.core_mid);
            put_px((int)roundf(vm.sx), (int)roundf(vm.sy), h.mats.core_hi);
        } else if (h.st == ST_IMPATIENT || h.skeptical) {
            Proj vl = hp({ -5.0f, 0.2f, 9.5f }), vr = hp({ +5.0f, 1.2f, 9.5f });
            draw_line_bold((int)roundf(vl.sx), (int)roundf(vl.sy), (int)roundf(vr.sx), (int)roundf(vr.sy), h.mats.core_mid);
            Proj pm = hp({ 0.0f, 0.7f, 9.7f });
            fill_circle(pm.sx, pm.sy, 1.4f * pm.sc, h.mats.core_hi);
        } else {
            float pulse = 0.85f + 0.15f * sinf(anim_t * 2.8f);
            Proj pm = hp({ 0.0f, 0.4f, 9.6f });
            fill_ellipse(pm.sx, pm.sy, 5.2f * pm.sc * pulse, 2.4f * pm.sc, h.mats.core_dim);
            Proj la = hp({ -5.5f, 0.4f, 9.6f }), lb = hp({ +5.5f, 0.4f, 9.6f });
            draw_line_bold((int)roundf(la.sx), (int)roundf(la.sy), (int)roundf(lb.sx), (int)roundf(lb.sy), h.mats.core_mid);
            fill_ellipse(pm.sx, pm.sy, 2.7f * pm.sc, 1.4f * pm.sc, h.mats.core_hi);
        }

        Proj r0 = hp({ -5.8f, 2.7f, 8.6f }), r1 = hp({ -2.8f, 2.7f, 9.3f });
        draw_line((int)roundf(r0.sx), (int)roundf(r0.sy), (int)roundf(r1.sx), (int)roundf(r1.sy), rgb565(0x9BB2C7));
    }

    if (hvec({ 0.0f, -5.0f, RZ }).z > 0.5f) {
        Proj m0 = hp({ -3.5f, -2.3f, 9.2f }), m1 = hp({ -4.3f, -8.3f, 9.0f });
        Proj m2 = hp({ +4.3f, -8.3f, 9.0f }), m3 = hp({ +3.5f, -2.3f, 9.2f });
        fill_convex_quad({ m0.sx, m0.sy }, { m1.sx, m1.sy }, { m2.sx, m2.sy }, { m3.sx, m3.sy }, h.mats.mask_mid);
        Proj g0 = hp({ -1.9f, -4.4f, 10.2f }), g1 = hp({ +1.9f, -4.4f, 10.2f });
        Proj g2 = hp({ -1.9f, -6.2f, 10.0f }), g3 = hp({ +1.9f, -6.2f, 10.0f });
        draw_line((int)roundf(g0.sx), (int)roundf(g0.sy), (int)roundf(g1.sx), (int)roundf(g1.sy), h.mats.mask_dark);
        draw_line((int)roundf(g2.sx), (int)roundf(g2.sy), (int)roundf(g3.sx), (int)roundf(g3.sy), h.mats.mask_dark);

        Vec3 fr_v = hvec({ -6.0f, -5.6f, 7.6f }), fl_v = hvec({ +6.0f, -5.6f, 7.6f });
        if (fr_v.z > 0.0f) { Proj pf = project3d(v3_add(h.center, fr_v)); draw_sphere_4tone(pf.sx, pf.sy, 3.0f * pf.sc, h.mats.mask_lit, h.mats.mask_mid, h.mats.mask_dark, h.mats.rim_tint); }
        if (fl_v.z > 0.0f) { Proj pf = project3d(v3_add(h.center, fl_v)); draw_sphere_4tone(pf.sx, pf.sy, 3.0f * pf.sc, h.mats.mask_lit, h.mats.mask_mid, h.mats.mask_dark, h.mats.rim_tint); }
    }
}

static void apply_impact_glitch(uint32_t now_ms) {
    if (!((now_ms / 40) & 1U)) return;
    for (int b = 0; b < 3; b++) {
        int y0 = 16 + (int)((now_ms * 7 + b * 31) % (EXOBOY_H - 36));
        int h = 3 + (b & 1), sh = ((b & 1) ? 7 : -8);
        for (int y = y0; y < y0 + h && y < EXOBOY_H; y++) {
            uint16_t * row = eb_fb + y * EXOBOY_W;
            if (sh > 0) { memmove(row + sh, row, (size_t)(EXOBOY_W - sh) * 2); memset(row, 0, (size_t)sh * 2); }
            else { int a = -sh; memmove(row, row + a, (size_t)(EXOBOY_W - a) * 2); memset(row + (EXOBOY_W - a), 0, (size_t)a * 2); }
        }
    }
}

// =====================================================================
// RESOLUCION DE ESTADO Y EJECUCION DE COLA 3D
// =====================================================================
static ExoState resolve_state(uint32_t now_ms) {
    if (now_ms < dazed_until_ms) return (now_ms - shock_start_ms < 450U) ? ST_SHOCK : ST_DAZED;
    if (exhausted_latch && current_activity != 2)             return ST_EXHAUSTED;
    if (current_activity == 2)                                return (fatigue >= 0.88f) ? ST_EXHAUSTED : ST_RUN;
    if (current_activity == 1)                                return ST_WALK;
    if (fabsf(target_x - op_x) > 2.0f)                        return ST_WALK_ROOM; // Prioridad sobre thermal para que siempre camine
    if (active_station != EXO_ST_NONE)                        return ST_INSPECT;
    if (thermal_throttle_active || current_soc_temp >= 48.0f) return ST_THERMAL;
    if (real_batt_pct <= 20 && !is_charging)                  return ST_LOW_BATT;
    if (is_charging)                                          return ST_CHARGING;
    if (now_ms < annoyed_until_ms)                            return ST_ANNOYED;
    if (now_ms < greet_until_ms)                              return (poke_count >= 11) ? ST_IMPATIENT : ST_GREET;
    if (kin_on_table_mode)                                    return ST_SLEEP;
    if (bored_s >= 6.0f && bored_s < 11.6f) {
        uint8_t r = idle_routine_idx % 3;
        if (r == 0) return ST_REPAIR;
        if (r == 1) return ST_GAMING;
        return ST_SELF_CHARGE;
    }
    return ST_IDLE;
}

static void spawn_particle3d(Vec3 pos, Vec3 vel, float life, uint8_t kind) {
    for (int i = 0; i < 14; i++) if (parts[i].life <= 0.0f) { parts[i] = { pos, vel, life, kind }; break; }
}

static void flush_render_queue(const OperatorMats & mats) {
    for (int i = 1; i < cmd_n; i++) {
        RenderCmd key = cmd_q[i];
        int j = i - 1;
        while (j >= 0 && cmd_q[j].z_sort > key.z_sort) { cmd_q[j + 1] = cmd_q[j]; j--; }
        cmd_q[j + 1] = key;
    }
    for (int i = 0; i < cmd_n; i++) {
        const RenderCmd & c = cmd_q[i];
        if (c.type == CMD_CAPSULE) draw_capsule_4tone(c.p[0], c.p[1], c.r0, c.r1, c.col0, c.col1, c.col2, c.col3);
        else if (c.type == CMD_SPHERE) draw_sphere_4tone(c.p[0].x, c.p[0].y, c.r0, c.col0, c.col1, c.col2, c.col3);
        else if (c.type == CMD_HEAD) draw_operator_head_3d(g_head_data);
        else if (c.type == CMD_SPARK) draw_spark_arc((int)roundf(c.p[0].x), (int)roundf(c.p[0].y), (int)roundf(c.r0), c.col0);
        else if (c.type == CMD_BOLT) draw_bolt((int)roundf(c.p[0].x), (int)roundf(c.p[0].y), c.col0);
        else if (c.type == CMD_CONSOLE) {
            fill_convex_quad(c.p[0], c.p[1], c.p[2], c.p[3], rgb565(0x1D252E));
            for (int k = 0; k < 4; k++) draw_line((int)roundf(c.p[k].x), (int)roundf(c.p[k].y), (int)roundf(c.p[(k + 1) & 3].x), (int)roundf(c.p[(k + 1) & 3].y), rgb565(0x5A6E82));
            draw_quad_subrect(c.p, 0.22f, 0.16f, 0.78f, 0.84f, rgb565(0x051822));
            float gx = 0.30f + (0.5f + 0.5f * sinf(anim_t * 6.5f)) * 0.38f;
            float gy = 0.28f + (0.5f + 0.5f * cosf(anim_t * 8.2f)) * 0.42f;
            draw_quad_subrect(c.p, gx, gy, gx + 0.12f, gy + 0.16f, c.col0);
            draw_quad_subrect(c.p, 0.26f, 0.68f, 0.48f, 0.78f, c.col1);
            draw_quad_subrect(c.p, 0.06f, 0.36f, 0.16f, 0.64f, rgb565(0x3C4B5C));
            draw_quad_subrect(c.p, 0.84f, 0.36f, 0.94f, 0.50f, rgb565(0xFF4545));
            draw_quad_subrect(c.p, 0.84f, 0.56f, 0.94f, 0.70f, rgb565(0x38E8FF));
        } else if (c.type == CMD_QUAD) {
            fill_convex_quad(c.p[0], c.p[1], c.p[2], c.p[3], c.col1);
            if (c.flags == 2) {
                draw_quad_subrect(c.p, 0.14f, 0.00f, 0.28f, 0.96f, mats.strap_hi);
                draw_quad_subrect(c.p, 0.72f, 0.00f, 0.86f, 0.96f, mats.strap_hi);
                draw_quad_subrect(c.p, 0.22f, 0.16f, 0.78f, 0.86f, mats.pouch_dark);
                draw_quad_subrect(c.p, 0.26f, 0.20f, 0.74f, 0.28f, mats.vest_hi);
                Vec2 cc = bilerp_quad(c.p, 0.50f, 0.54f);
                fill_circle(cc.x, cc.y, 4.2f, mats.core_dim);
                fill_circle(cc.x, cc.y, 2.6f, mats.core_mid);
                fill_circle(cc.x, cc.y, 1.1f, mats.core_hi);
            } else if (c.flags == 32) {
                draw_quad_subrect(c.p, 0.08f, 0.08f, 0.32f, 0.70f, mats.pouch_lit);
                draw_quad_subrect(c.p, 0.38f, 0.08f, 0.62f, 0.70f, mats.pouch_lit);
                draw_quad_subrect(c.p, 0.68f, 0.08f, 0.92f, 0.70f, mats.pouch_lit);
                draw_quad_subrect(c.p, 0.00f, 0.76f, 1.00f, 0.98f, mats.vest_seam);
                draw_quad_subrect(c.p, 0.42f, 0.76f, 0.58f, 0.98f, mats.buckle_hi);
            } else if (c.flags == 8 || c.flags == 64) {
                draw_quad_subrect(c.p, 0.00f, 0.76f, 1.00f, 0.98f, mats.vest_seam);
            } else if (c.flags == 16) {
                draw_quad_subrect(c.p, 0.16f, 0.12f, 0.84f, 0.36f, mats.pouch_dark);
                draw_quad_subrect(c.p, 0.42f, 0.16f, 0.58f, 0.78f, mats.core_dim);
                draw_quad_subrect(c.p, 0.46f, 0.20f, 0.54f, 0.72f, mats.core_mid);
                draw_quad_subrect(c.p, 0.18f, 0.52f, 0.36f, 0.78f, mats.pouch_lit);
                draw_quad_subrect(c.p, 0.64f, 0.52f, 0.82f, 0.78f, mats.pouch_lit);
            }
        }
    }
}

static void render_exoboy_frame(uint32_t now_ms, uint8_t runner_ctx, bool step_pulse) {
    (void)runner_ctx;
    float dt = (last_tick_ms == 0) ? 0.02f : clampf((float)(now_ms - last_tick_ms) * 0.001f, 0.008f, 0.16f);
    last_tick_ms = now_ms;
    anim_t += dt;

    update_oscilloscope(now_ms, step_pulse);
    if (poke_count > 0 && (now_ms - last_poke_ms > 25000U)) poke_count = 0;

    if (current_activity == 2) {
        fatigue = clampf(fatigue + dt * ((kin_actual_bpm >= 150.0f) ? 0.16f : 0.11f), 0.0f, 1.0f);
        if (fatigue >= 0.72f) exhausted_latch = true;
        bored_s = 0.0f; active_station = EXO_ST_NONE; silent_patrol = false; target_x = 0.0f; annoyed_until_ms = 0;
    } else if (current_activity == 1) {
        fatigue = clampf(fatigue - dt * 0.04f, 0.0f, 1.0f);
        if (fatigue < 0.25f) exhausted_latch = false;
        bored_s = 0.0f; active_station = EXO_ST_NONE; silent_patrol = false; target_x = 0.0f; annoyed_until_ms = 0;
    } else {
        fatigue = clampf(fatigue - dt * 0.14f, 0.0f, 1.0f);
        if (fatigue < 0.22f) exhausted_latch = false;

        if (active_station != EXO_ST_NONE && station_arrived && now_ms > station_hold_until && station_hold_until != 0) {
            active_station = EXO_ST_NONE; silent_patrol = false; station_arrived = false;
            station_announced = false; station_hold_until = 0; target_x = 0.0f;
        }

        if (active_station == EXO_ST_NONE && fabsf(op_x) < 2.5f &&
            !is_charging && !kin_on_table_mode && now_ms >= dazed_until_ms &&
            now_ms >= greet_until_ms && now_ms >= annoyed_until_ms) {
            bored_s += dt;
            if (bored_s >= 11.8f) {
                bored_s = 0.0f;
                idle_routine_idx = (idle_routine_idx + 1) % 4;
                if (idle_routine_idx == 3) {
                    static const ExoStation patrol_order[5] = { EXO_ST_PWR, EXO_ST_OSC, EXO_ST_TEMP, EXO_ST_GNSS, EXO_ST_RF };
                    ExoStation ps = patrol_order[(patrol_seq_idx++) % 5];
                    silent_patrol = true;
                    exoboy_inspect_station(ps);
                    idle_routine_idx = 0;
                }
            }
        } else {
            bored_s = 0.0f;
        }
    }

    // Navegacion agil + TEXTO INSTANTANEO en cuanto llega al instrumento (0ms delay)
    if (current_activity == 1 || current_activity == 2) {
        op_x += (0.0f - op_x) * (1.0f - expf(-9.0f * dt));
    } else if (now_ms >= dazed_until_ms && now_ms >= greet_until_ms && now_ms >= annoyed_until_ms) {
        float dx_nav = target_x - op_x;
        if (fabsf(dx_nav) > 2.0f) {
            station_arrived = false;
            if (cur_hip_y > 28.0f) {
                float step = 108.0f * dt;
                op_x += (dx_nav > 0.0f) ? fminf(step, dx_nav) : fmaxf(-step, dx_nav);
            }
        } else {
            op_x = target_x;
            if (active_station != EXO_ST_NONE) {
                if (!station_arrived) {
                    station_arrived    = true;
                    station_hold_until = now_ms + (silent_patrol ? 2600U : 4200U);
                    if (!station_announced && !silent_patrol) {
                        station_announced = true;
                        announce_station_reading(active_station);
                    }
                }
            }
        }
    }

    ExoState     st   = resolve_state(now_ms);
    OperatorMats mats = get_operator_mats(st, op_x);

    room_slide += (((st == ST_WALK || st == ST_RUN) ? 1.0f : 0.0f) - room_slide) * (1.0f - expf(-9.5f * dt));
    if (st == ST_SHOCK) { cam_shake_x = sinf(anim_t * 68.0f) * 4.5f; cam_shake_y = cosf(anim_t * 54.0f) * 2.8f; }
    else                { cam_shake_x *= expf(-16.0f * dt); cam_shake_y *= expf(-16.0f * dt); }

    if (step_pulse) { step_squash = 1.0f; spawn_particle3d({ op_x - 4.0f, 1.5f, 0.0f }, { -16.0f, 9.0f, 0.0f }, 0.34f, 0); }
    step_squash *= expf(-10.0f * dt);

    if (now_ms >= next_glance_ms) {
        next_glance_ms = now_ms + 2200 + (uint32_t)random(0, 2400);
        int r = random(0, 100);
        if (r < 38)      { glance_yaw = -0.52f; glance_pitch = -0.04f; }
        else if (r < 70) { glance_yaw =  0.02f; glance_pitch = -0.02f; }
        else             { glance_yaw =  0.52f; glance_pitch = -0.05f; }
    }

    float br_freq   = (st == ST_EXHAUSTED) ? 7.5f : ((st == ST_LOW_BATT || st == ST_SLEEP) ? 1.5f : 2.1f);
    float breath    = 0.5f - 0.5f * cosf(anim_t * br_freq);
    float breath_hd = 0.5f - 0.5f * cosf((anim_t - 0.24f) * br_freq);

    float tgt_head_yaw   = clampf(kin_grav_x_g * 0.78f + glance_yaw, -0.78f, 0.78f);
    float tgt_pelvis_yaw = clampf(sinf(anim_t * 0.38f) * 0.12f + tgt_head_yaw * 0.25f, -0.35f, 0.35f);
    float tgt_chest_yaw  = tgt_pelvis_yaw + (tgt_head_yaw - tgt_pelvis_yaw) * 0.25f;
    float tgt_pitch      = clampf((kin_grav_y_g + 0.35f) * 0.42f + glance_pitch, -0.25f, 0.32f);
    float tgt_roll       = clampf((tgt_head_yaw - tgt_chest_yaw) * 0.14f, -0.15f, 0.15f);
    float tgt_hip_y      = 23.5f - breath * 0.4f, tgt_lean_z = 0.5f;
    float tgt_boot_pit_r = 0.0f, tgt_boot_pit_l = 0.0f;

    Vec3 tgt_foot_r_l = { -5.8f, 2.2f, 12.2f }, tgt_foot_l_l = { +5.8f, 2.2f, 12.2f };
    Vec3 tgt_hand_r_l = { -11.0f, 26.5f + breath * 0.4f, 8.2f }, tgt_hand_l_l = { +11.0f, 26.5f + breath * 0.4f, 8.2f };

    if (st == ST_WALK_ROOM) {
        float dir = (target_x >= op_x) ? 1.0f : -1.0f;
        gait_phase += dt * 11.5f; if (gait_phase > 6.28318f) gait_phase -= 6.28318f;
        float sb = sinf(gait_phase), cb = cosf(gait_phase), cnt = sb * 0.18f;
        tgt_pelvis_yaw = dir * 1.30f + cnt; tgt_chest_yaw = dir * 1.30f - cnt * 1.1f; tgt_head_yaw = dir * 1.15f;
        tgt_pitch = 0.04f; tgt_roll = 0.0f; tgt_hip_y = 35.0f + fabsf(sb) * 1.8f; tgt_lean_z = 3.4f;
        tgt_foot_r_l = { -5.2f, 2.2f + fmaxf(0.0f, cb) * 5.2f, sb * 12.5f };
        tgt_foot_l_l = { +5.2f, 2.2f + fmaxf(0.0f, -cb) * 5.2f, -sb * 12.5f };
        tgt_boot_pit_r = sb * 1.4f; tgt_boot_pit_l = -sb * 1.4f;
        tgt_hand_r_l = { -12.2f, tgt_hip_y + 5.0f + fabsf(sb) * 2.4f, -sb * 9.5f + 1.5f };
        tgt_hand_l_l = { +12.2f, tgt_hip_y + 5.0f + fabsf(sb) * 2.4f, +sb * 9.5f + 1.5f };
    } else if (st == ST_INSPECT) {
        bool is_left   = (active_station == EXO_ST_PWR || active_station == EXO_ST_OSC || active_station == EXO_ST_TEMP);
        float sgn      = is_left ? -1.0f : 1.0f;
        bool reporting = (station_announced && !silent_patrol);

        tgt_hip_y = 35.0f - breath * 0.4f; tgt_lean_z = 2.6f;
        tgt_foot_r_l = { -5.8f, 2.2f, 2.5f }; tgt_foot_l_l = { +5.8f, 2.2f, -2.0f };
        tgt_pelvis_yaw = sgn * (reporting ? 2.15f : 2.58f);
        tgt_chest_yaw  = sgn * (reporting ? 1.95f : 2.68f);
        tgt_head_yaw   = sgn * (reporting ? 0.92f : 2.75f);
        tgt_pitch      = (active_station == EXO_ST_TEMP || active_station == EXO_ST_GNSS) ? -0.14f : 0.08f;
        tgt_roll       = 0.0f;

        float tw = sinf(anim_t * 6.0f) * 2.2f;
        if (is_left) { tgt_hand_r_l = { -4.5f, 47.0f + tw, 16.5f }; tgt_hand_l_l = { +11.8f, 36.0f, 3.0f }; }
        else         { tgt_hand_l_l = { +4.5f, 47.0f + tw, 16.5f }; tgt_hand_r_l = { -11.8f, 36.0f, 3.0f }; }
    } else if (st == ST_GREET) {
        bool seated = (fabsf(op_x) < 2.5f && active_station == EXO_ST_NONE);
        tgt_pelvis_yaw = 0.04f; tgt_chest_yaw = 0.02f; tgt_head_yaw = 0.0f;
        tgt_pitch = -0.04f; tgt_roll = (poke_count >= 6) ? 0.18f : -0.06f;
        tgt_hip_y = seated ? 23.5f : 35.0f;
        tgt_foot_r_l = seated ? Vec3{ -5.8f, 2.2f, 12.2f } : Vec3{ -5.8f, 2.2f, 2.5f };
        tgt_foot_l_l = seated ? Vec3{ +5.8f, 2.2f, 12.2f } : Vec3{ +5.8f, 2.2f, -2.0f };
        tgt_hand_r_l = { -10.5f, tgt_hip_y + 22.0f, 11.0f };
        tgt_hand_l_l = seated ? Vec3{ +11.0f, 26.5f, 8.2f } : Vec3{ +12.5f, 36.5f, 1.5f };
    } else if (st == ST_IMPATIENT) {
        tgt_pelvis_yaw = 0.0f; tgt_chest_yaw = 0.0f; tgt_head_yaw = 0.0f; tgt_pitch = 0.04f; tgt_roll = 0.08f;
        tgt_hip_y = 35.0f - breath * 0.5f; tgt_lean_z = 1.5f;
        tgt_foot_r_l = { -6.5f, 2.2f, 1.5f }; tgt_foot_l_l = { +6.5f, 2.2f, 1.5f };
        tgt_hand_r_l = { -10.2f, 37.5f, 2.0f }; tgt_hand_l_l = { +10.2f, 37.5f, 2.0f };
    } else if (st == ST_ANNOYED) {
        bool seated = (fabsf(op_x) < 2.5f);
        tgt_pelvis_yaw = -2.20f; tgt_chest_yaw = -2.35f; tgt_head_yaw = -1.65f; tgt_pitch = 0.10f; tgt_roll = -0.06f;
        tgt_hip_y = seated ? 23.5f : 35.0f;
        tgt_foot_r_l = seated ? Vec3{ -5.8f, 2.2f, 12.2f } : Vec3{ -6.2f, 2.2f, 2.5f };
        tgt_foot_l_l = seated ? Vec3{ +5.8f, 2.2f, 12.2f } : Vec3{ +6.2f, 2.2f, -2.0f };
        tgt_hand_r_l = { +6.5f, tgt_hip_y + 15.5f, 9.5f }; tgt_hand_l_l = { -6.5f, tgt_hip_y + 13.5f, 10.5f };
    } else if (st == ST_REPAIR) {
        tgt_pelvis_yaw = -0.18f; tgt_chest_yaw = -0.22f; tgt_head_yaw = -0.10f; tgt_pitch = 0.28f; tgt_roll = -0.10f; tgt_lean_z = 2.0f;
        tgt_hand_l_l = { +2.5f, 37.5f, 14.5f };
        tgt_hand_r_l = { -2.2f + sinf(anim_t * 15.0f) * 1.1f, 39.2f + cosf(anim_t * 13.0f) * 0.9f, 14.8f };
    } else if (st == ST_GAMING) {
        float tilt = sinf(anim_t * 3.8f);
        tgt_pelvis_yaw = 0.08f; tgt_chest_yaw = 0.08f + tilt * 0.06f; tgt_head_yaw = 0.06f + tilt * 0.10f;
        tgt_pitch = 0.26f; tgt_roll = tilt * 0.09f; tgt_lean_z = -1.2f;
        tgt_hand_r_l = { -6.5f, 35.5f + tilt * 1.2f, 14.2f }; tgt_hand_l_l = { +6.5f, 35.5f - tilt * 1.2f, 14.2f };
    } else if (st == ST_SELF_CHARGE) {
        tgt_pelvis_yaw = 0.0f; tgt_chest_yaw = 0.0f; tgt_head_yaw = 0.0f; tgt_pitch = 0.18f; tgt_roll = 0.0f; tgt_lean_z = -0.5f;
        tgt_hand_r_l = { -11.5f, 27.5f, 8.5f }; tgt_hand_l_l = { +11.5f, 27.5f, 8.5f };
    } else if (st == ST_WALK || st == ST_RUN) {
        bool run = (st == ST_RUN);
        float bpm = (kin_actual_bpm >= 45.0f) ? kin_actual_bpm : (run ? 165.0f : 108.0f);
        gait_phase += dt * (bpm / 60.0f) * 3.14159f; if (gait_phase > 6.28318f) gait_phase -= 6.28318f;
        float sb = sinf(gait_phase), cb = cosf(gait_phase), cnt = sb * (run ? 0.24f : 0.14f);
        tgt_pelvis_yaw = 0.78f + cnt; tgt_chest_yaw = 0.78f - cnt * 1.15f; tgt_head_yaw = 0.58f + sinf(anim_t * 1.6f) * 0.08f;
        tgt_pitch = 0.05f; tgt_roll = 0.05f; tgt_lean_z = run ? 7.4f : 3.4f;
        tgt_hip_y = (run ? 36.4f : 35.0f) + fabsf(sb) * (run ? 3.5f : 1.8f) - step_squash * 2.0f;
        tgt_foot_r_l = { -5.4f, 2.2f + fmaxf(0.0f, cb) * (run ? 11.0f : 5.5f), sb * (run ? 18.0f : 11.8f) };
        tgt_foot_l_l = { +5.4f, 2.2f + fmaxf(0.0f, -cb) * (run ? 11.0f : 5.5f), -sb * (run ? 18.0f : 11.8f) };
        tgt_boot_pit_r = sb * (run ? 2.4f : 1.4f); tgt_boot_pit_l = -tgt_boot_pit_r;
        float asw = run ? 15.0f : 9.8f;
        tgt_hand_r_l = { -12.6f, tgt_hip_y + (run ? 11.0f : 5.8f) + fabsf(sb) * 2.8f, -sb * asw + 2.0f };
        tgt_hand_l_l = { +12.6f, tgt_hip_y + (run ? 11.0f : 5.8f) + fabsf(sb) * 2.8f, +sb * asw + 2.0f };
        if ((int)(gait_phase * 2.0f) != (int)((gait_phase - 0.12f) * 2.0f) && random(0, 100) < 45)
            spawn_particle3d({ -6.0f, 1.5f, 0.0f }, { -16.0f, 8.0f, 0.0f }, 0.34f, 0);
    } else if (st == ST_EXHAUSTED) {
        tgt_pelvis_yaw = 0.48f; tgt_chest_yaw = 0.52f; tgt_head_yaw = 0.28f; tgt_pitch = 0.28f + sinf(anim_t * 7.5f) * 0.07f;
        tgt_roll = 0.08f; tgt_hip_y = 29.5f - breath * 2.0f; tgt_lean_z = 10.5f;
        tgt_foot_r_l = { -6.8f, 2.2f, 2.5f }; tgt_foot_l_l = { +6.8f, 2.2f, -1.5f };
    } else if (st == ST_CHARGING) {
        float hv = 3.2f + sinf(anim_t * 3.0f) * 2.0f;
        tgt_pelvis_yaw = sinf(anim_t * 0.85f) * 0.35f; tgt_chest_yaw = tgt_pelvis_yaw; tgt_head_yaw = tgt_pelvis_yaw * 0.55f;
        tgt_pitch = -0.15f; tgt_hip_y = 35.0f + hv;
        tgt_foot_r_l = { -5.8f, 4.0f + hv * 0.8f, 2.0f }; tgt_foot_l_l = { +5.8f, 5.0f + hv * 0.8f, -2.0f };
        tgt_hand_r_l = { -16.5f, tgt_hip_y + 10.5f + sinf(anim_t * 3.5f) * 2.0f, 5.0f };
        tgt_hand_l_l = { +16.5f, tgt_hip_y + 10.5f - sinf(anim_t * 3.5f) * 2.0f, 5.0f };
    } else if (st == ST_SHOCK) {
        float sh = sinf(anim_t * 40.0f) * 2.5f;
        tgt_pelvis_yaw = 0.10f + sinf(anim_t * 36.0f) * 0.16f; tgt_chest_yaw = tgt_pelvis_yaw - 0.12f;
        tgt_head_yaw = sinf(anim_t * 42.0f) * 0.40f; tgt_pitch = -0.22f; tgt_roll = sinf(anim_t * 42.0f) * 0.24f;
        tgt_hip_y = 32.5f; tgt_lean_z = -6.0f;
        tgt_foot_r_l = { -8.0f, 2.2f, 4.0f }; tgt_foot_l_l = { +8.0f, 3.5f, -3.0f };
        tgt_hand_r_l = { -18.5f, 54.0f + sh, 8.0f }; tgt_hand_l_l = { +18.5f, 52.0f - sh, 8.0f };
    } else if (st == ST_DAZED) {
        tgt_pelvis_yaw = 0.14f + sinf(anim_t * 4.2f) * 0.20f; tgt_chest_yaw = tgt_pelvis_yaw + sinf(anim_t * 4.2f - 0.4f) * 0.14f;
        tgt_head_yaw = sinf(anim_t * 4.8f) * 0.40f; tgt_pitch = 0.12f + cosf(anim_t * 4.8f) * 0.15f;
        tgt_roll = sinf(anim_t * 5.2f) * 0.26f;
        tgt_hip_y = 33.0f - fabsf(sinf(anim_t * 4.5f)) * 1.4f; tgt_lean_z = -2.0f + cosf(anim_t * 4.5f) * 2.4f;
        tgt_foot_r_l = { -7.2f, 2.2f, 3.2f }; tgt_foot_l_l = { +7.2f, 2.2f, -2.5f };
        tgt_hand_l_l = { +17.5f, 41.0f + sinf(anim_t * 4.5f) * 3.0f, 6.0f };
    } else if (st == ST_LOW_BATT) {
        tgt_pelvis_yaw = -0.25f; tgt_chest_yaw = -0.30f; tgt_head_yaw = -0.45f; tgt_pitch = 0.28f; tgt_roll = 0.12f;
        tgt_hip_y = 23.2f - breath * 0.7f; tgt_lean_z = 4.8f;
        tgt_hand_r_l = { -9.5f, 24.5f, 11.0f }; tgt_hand_l_l = { +9.5f, 24.5f, 11.0f };
    } else if (st == ST_THERMAL) {
        tgt_pelvis_yaw = -0.20f; tgt_chest_yaw = -0.24f; tgt_head_yaw = -0.15f + sinf(anim_t * 2.4f) * 0.14f;
        tgt_pitch = 0.08f; tgt_roll = -0.08f; tgt_hip_y = 34.5f - breath * 1.0f; tgt_lean_z = -1.0f;
        tgt_foot_r_l = { -5.8f, 2.2f, 2.5f }; tgt_foot_l_l = { +5.8f, 2.2f, -2.0f };
        tgt_hand_r_l = { -6.0f, 52.0f, 12.0f }; tgt_hand_l_l = { +12.4f, 36.0f, 0.0f };
    } else if (st == ST_SLEEP) {
        tgt_pelvis_yaw = 0.14f; tgt_chest_yaw = 0.16f; tgt_head_yaw = 0.18f;
        tgt_pitch = 0.45f + sinf(anim_t * 1.3f) * 0.12f; tgt_roll = 0.18f;
        tgt_hip_y = 22.8f - breath * 0.5f; tgt_lean_z = 4.2f;
        tgt_hand_r_l = { -6.5f, 25.5f, 11.2f }; tgt_hand_l_l = { +6.5f, 25.5f, 11.2f };
    }

    float k_rot  = 1.0f - expf(-11.0f * dt);
    float k_body = 1.0f - expf(-9.5f * dt);
    float k_pose = 1.0f - expf(-((st == ST_WALK || st == ST_RUN || st == ST_WALK_ROOM || st == ST_SHOCK) ? 22.0f : 14.0f) * dt);
    if (!pose_inited) { pose_inited = true; k_rot = k_body = k_pose = 1.0f; }

    head_yaw += (tgt_head_yaw - head_yaw) * k_rot; head_pitch += (tgt_pitch - head_pitch) * k_rot;
    head_roll += (tgt_roll - head_roll) * k_rot; pelvis_yaw += (tgt_pelvis_yaw - pelvis_yaw) * k_body;
    chest_yaw += (tgt_chest_yaw - chest_yaw) * k_body; cur_hip_y += (tgt_hip_y - cur_hip_y) * k_pose;
    cur_lean_z += (tgt_lean_z - cur_lean_z) * k_pose;
    cur_boot_pit_r += (tgt_boot_pit_r - cur_boot_pit_r) * k_pose; cur_boot_pit_l += (tgt_boot_pit_l - cur_boot_pit_l) * k_pose;
    cur_foot_r_l = v3_lerp(cur_foot_r_l, tgt_foot_r_l, k_pose); cur_foot_l_l = v3_lerp(cur_foot_l_l, tgt_foot_l_l, k_pose);
    cur_hand_r_l = v3_lerp(cur_hand_r_l, tgt_hand_r_l, k_pose); cur_hand_l_l = v3_lerp(cur_hand_l_l, tgt_hand_l_l, k_pose);

    float py_c = cosf(pelvis_yaw), py_s = sinf(pelvis_yaw), cy_c = cosf(chest_yaw), cy_s = sinf(chest_yaw);
    float base_x = op_x + ((st == ST_DAZED) ? (sinf(anim_t * 4.5f) * 3.8f) : 0.0f);
    auto to_pw = [&](Vec3 loc) { Vec3 r = rot_y(loc, py_c, py_s); r.x += base_x; return r; };
    auto to_cw = [&](Vec3 loc) { Vec3 r = rot_y(loc, cy_c, cy_s); r.x += base_x; return r; };

    Vec3 hip_w   = to_pw({ 0.0f, cur_hip_y, 0.0f });
    Vec3 waist_w = to_pw({ 0.0f, cur_hip_y + 8.8f, cur_lean_z * 0.35f });
    Vec3 chest_w = v3_add(waist_w, rot_y({ 0.0f, 15.2f + breath * ((st == ST_EXHAUSTED) ? 1.8f : 0.6f) - step_squash * 1.2f, cur_lean_z * 0.65f }, cy_c, cy_s));
    Vec3 head_w  = v3_add(chest_w, rot_y({ sinf(head_roll) * 1.5f, 12.6f + breath_hd * 0.5f - ((st == ST_LOW_BATT || st == ST_SLEEP || st == ST_EXHAUSTED) ? 1.4f : 0.0f),
                                           cur_lean_z * 0.18f + sinf(head_pitch) * 1.3f }, cy_c, cy_s));

    Vec3 sh_r_w  = v3_add(chest_w, rot_y({ -11.4f, -1.2f, 0.0f }, cy_c, cy_s));
    Vec3 sh_l_w  = v3_add(chest_w, rot_y({ +11.4f, -1.2f, 0.0f }, cy_c, cy_s));
    Vec3 hip_r_w = v3_add(hip_w,   rot_y({  -5.2f, -0.8f, 0.0f }, py_c, py_s));
    Vec3 hip_l_w = v3_add(hip_w,   rot_y({  +5.2f, -0.8f, 0.0f }, py_c, py_s));

    Vec3 foot_r_w = to_pw(cur_foot_r_l), foot_l_w = to_pw(cur_foot_l_l);
    Vec3 hand_r_w = to_cw(cur_hand_r_l), hand_l_w = to_cw(cur_hand_l_l);

    float hy_c = cosf(head_yaw), hy_s = sinf(head_yaw), hp_c = cosf(head_pitch), hp_s = sinf(head_pitch), hr_c = cosf(head_roll), hr_s = sinf(head_roll);
    if (st == ST_DAZED) hand_r_w = v3_add(head_w, rot_head({ -8.8f, 1.5f + sinf(anim_t * 9.0f) * 1.5f, 4.8f }, hy_c, hy_s, hp_c, hp_s, hr_c, hr_s));

    Vec3 fwd_p = rot_y({ 0.0f, 0.15f, 1.0f }, py_c, py_s);
    Vec3 knee_r, ankle_r, knee_l, ankle_l, elbow_r, wrist_r, elbow_l, wrist_l;
    solve_ik_3d(hip_r_w, foot_r_w, 16.8f, 16.8f, fwd_p, &knee_r, &ankle_r);
    solve_ik_3d(hip_l_w, foot_l_w, 16.8f, 16.8f, fwd_p, &knee_l, &ankle_l);

    if (st == ST_EXHAUSTED) { hand_r_w = v3_add(knee_r, { 0.0f, 1.5f, 1.0f }); hand_l_w = v3_add(knee_l, { 0.0f, 1.5f, 1.0f }); }

    Vec3 pole_er = rot_y((st == ST_IMPATIENT || st == ST_ANNOYED) ? Vec3{ -1.0f, -0.15f, -0.20f }
                       : ((st == ST_REPAIR || st == ST_GAMING || st == ST_INSPECT) ? Vec3{ -0.85f, -0.55f, -0.40f } : Vec3{ -0.68f, -0.25f, -0.82f }), cy_c, cy_s);
    Vec3 pole_el = rot_y((st == ST_IMPATIENT || st == ST_ANNOYED) ? Vec3{ +1.0f, -0.15f, -0.20f }
                       : ((st == ST_REPAIR || st == ST_GAMING || st == ST_INSPECT) ? Vec3{ +0.85f, -0.55f, -0.40f } : Vec3{ +0.68f, -0.25f, -0.82f }), cy_c, cy_s);
    solve_ik_3d(sh_r_w, hand_r_w, 12.6f, 12.0f, pole_er, &elbow_r, &wrist_r);
    solve_ik_3d(sh_l_w, hand_l_w, 12.6f, 12.0f, pole_el, &elbow_l, &wrist_l);

    if (st == ST_REPAIR && random(0, 100) < 42) {
        Vec3 sp_pos = v3_lerp(wrist_r, wrist_l, 0.5f);
        Vec3 sp_vel = { (float)random(-28, 28), (float)random(8, 30), (float)random(-12, 18) };
        spawn_particle3d(sp_pos, sp_vel, 0.28f + (float)random(0, 15) * 0.01f, (random(0, 2) == 0) ? 1 : 2);
    }

    Proj ph_scr = project3d(head_w), pf_scr = project3d({ base_x, 0.0f, 0.0f });
    last_op_sx = ph_scr.sx; last_op_head_y = ph_scr.sy - 24.0f; last_op_feet_y = pf_scr.sy + 8.0f;

    // 1. Sala panoramica + foco luminoso en el piso siguiendo al operador + sombra de contacto
    draw_dst = eb_fb;
    draw_control_room(st, now_ms);
    fill_ellipse(pf_scr.sx, pf_scr.sy + 2.0f, 34.0f, 7.5f, rgb565(0x0A151E));
    fill_ellipse(pf_scr.sx, pf_scr.sy + 2.0f, (st == ST_CHARGING) ? 16.0f : 23.0f, 4.4f, rgb565(0x020305));

    if (st == ST_SELF_CHARGE) {
        float ph = fmodf(anim_t * 1.1f, 1.0f), rr = 10.0f + ph * 22.0f;
        uint16_t rc = (ph > 0.72f) ? mats.core_dim : mats.core_mid;
        Proj rp = project3d({ base_x + rr, 1.0f, 0.0f });
        for (int i = 1; i <= 16; i++) {
            float a = (float)i * (6.283185f / 16.0f);
            Proj rcur = project3d({ base_x + cosf(a) * rr, 1.0f, sinf(a) * rr });
            draw_line((int)roundf(rp.sx), (int)roundf(rp.sy), (int)roundf(rcur.sx), (int)roundf(rcur.sy), rc);
            rp = rcur;
        }
    }

    // 2. Cola 3D
    cmd_n = 0;
    push_office_chair_3d(mats);

    Vec3 toe_r = rot_y({ 0.0f, -0.3f + cur_boot_pit_r, 6.2f }, py_c, py_s);
    Vec3 toe_l = rot_y({ 0.0f, -0.3f + cur_boot_pit_l, 6.2f }, py_c, py_s);
    Vec3 sole_off = { 0.0f, -1.6f, 0.0f };

    push_capsule3d(hip_r_w, knee_r, 4.5f, 3.8f, mats.suit, mats.rim_tint);
    push_capsule3d(v3_lerp(hip_r_w, knee_r, 0.25f), v3_lerp(hip_r_w, knee_r, 0.75f), 4.4f, 4.1f, mats.armor, mats.rim_tint, 0.15f);
    push_sphere3d(knee_r, 4.0f, mats.pad, mats.rim_tint, 0.25f);
    push_capsule3d(knee_r, ankle_r, 3.8f, 3.3f, mats.suit, mats.rim_tint);
    push_capsule3d(v3_lerp(knee_r, ankle_r, 0.20f), v3_lerp(knee_r, ankle_r, 0.78f), 3.7f, 3.5f, mats.pad, mats.rim_tint, 0.15f);
    push_capsule3d(v3_add(ankle_r, sole_off), v3_add(v3_add(ankle_r, toe_r), sole_off), 2.7f, 2.4f, mats.sole, 0, 0.3f);
    push_capsule3d(ankle_r, v3_add(ankle_r, toe_r), 3.6f, 3.1f, mats.gloves, mats.rim_tint, 0.55f);

    push_capsule3d(hip_l_w, knee_l, 4.5f, 3.8f, mats.suit, mats.rim_tint);
    push_capsule3d(v3_lerp(hip_l_w, knee_l, 0.25f), v3_lerp(hip_l_w, knee_l, 0.75f), 4.4f, 4.1f, mats.armor, mats.rim_tint, 0.15f);
    push_sphere3d(knee_l, 4.0f, mats.pad, mats.rim_tint, 0.25f);
    push_capsule3d(knee_l, ankle_l, 3.8f, 3.3f, mats.suit, mats.rim_tint);
    push_capsule3d(v3_lerp(knee_l, ankle_l, 0.20f), v3_lerp(knee_l, ankle_l, 0.78f), 3.7f, 3.5f, mats.pad, mats.rim_tint, 0.15f);
    push_capsule3d(v3_add(ankle_l, sole_off), v3_add(v3_add(ankle_l, toe_l), sole_off), 2.7f, 2.4f, mats.sole, 0, 0.3f);
    push_capsule3d(ankle_l, v3_add(ankle_l, toe_l), 3.6f, 3.1f, mats.gloves, mats.rim_tint, 0.55f);

    push_torso_segment(hip_w, waist_w, py_c, py_s, py_c, py_s, 7.8f, 4.8f, 8.6f, 5.2f, mats, false);
    push_torso_segment(waist_w, chest_w, py_c, py_s, cy_c, cy_s, 8.6f, 5.2f, 10.4f, 5.8f, mats, true);
    push_back_pack(chest_w, cy_c, cy_s, mats);

    push_sphere3d(sh_r_w, 4.3f, mats.armor, mats.rim_tint, 0.5f);
    push_sphere3d(sh_l_w, 4.3f, mats.armor, mats.rim_tint, 0.5f);

    push_capsule3d(sh_r_w, elbow_r, 3.6f, 3.1f, mats.suit, mats.rim_tint);
    push_capsule3d(elbow_r, wrist_r, 3.0f, 2.6f, mats.suit, mats.rim_tint);
    push_capsule3d(v3_lerp(elbow_r, wrist_r, 0.22f), v3_lerp(elbow_r, wrist_r, 0.72f), 3.1f, 2.9f, mats.armor, mats.rim_tint, 0.15f);
    push_capsule3d(v3_lerp(elbow_r, wrist_r, 0.72f), wrist_r, 2.9f, 2.8f, mats.gloves, mats.rim_tint, 0.2f);
    push_sphere3d(wrist_r, 3.0f, mats.gloves, mats.rim_tint, 0.4f);

    push_capsule3d(sh_l_w, elbow_l, 3.6f, 3.1f, mats.suit, mats.rim_tint);
    push_capsule3d(elbow_l, wrist_l, 3.0f, 2.6f, mats.suit, mats.rim_tint);
    push_capsule3d(v3_lerp(elbow_l, wrist_l, 0.22f), v3_lerp(elbow_l, wrist_l, 0.72f), 3.1f, 2.9f, mats.armor, mats.rim_tint, 0.15f);
    push_capsule3d(v3_lerp(elbow_l, wrist_l, 0.72f), wrist_l, 2.9f, 2.8f, mats.gloves, mats.rim_tint, 0.2f);
    push_capsule3d(v3_lerp(elbow_l, wrist_l, 0.76f), v3_lerp(elbow_l, wrist_l, 0.90f), 3.2f, 3.2f, mats.watch, 0, 0.6f);
    push_sphere3d(wrist_l, 3.0f, mats.gloves, mats.rim_tint, 0.4f);

    push_capsule3d(v3_add(chest_w, { 0.0f, -0.5f, 0.0f }), v3_add(chest_w, { 0.0f, 4.3f, 0.0f }), 4.5f, 4.1f, mats.pad, mats.rim_tint, 0.4f);
    Vec3 hose_top = v3_add(head_w, rot_head({ +5.8f, -6.2f, 7.6f }, hy_c, hy_s, hp_c, hp_s, hr_c, hr_s));
    Vec3 hose_mid = v3_add(chest_w, rot_y({ +8.2f, -1.5f, 8.2f }, cy_c, cy_s));
    Vec3 hose_bot = v3_add(chest_w, rot_y({ +7.2f, -11.5f, 5.8f }, cy_c, cy_s));
    push_capsule3d(hose_top, hose_mid, 1.5f, 1.5f, mats.hose, 0, 0.35f);
    push_capsule3d(hose_mid, hose_bot, 1.5f, 1.5f, mats.hose, 0, 0.30f);

    if (st == ST_REPAIR) {
        Vec3 tip = v3_lerp(wrist_r, wrist_l, 0.55f);
        push_capsule3d(wrist_r, tip, 1.6f, 0.9f, mats.welder, 0, 1.2f);
        if (cmd_n < MAX_CMDS && ((now_ms / 60) & 1U)) {
            Proj pt = project3d(tip);
            cmd_q[cmd_n++] = { CMD_SPARK, pt.z + 2.0f, { { pt.sx, pt.sy }, {}, {}, {} }, 4.5f, 0, rgb565(0xD8F8FF), 0, 0, 0, 0 };
        }
    } else if (st == ST_GAMING && cmd_n < MAX_CMDS) {
        Vec3 cc = v3_mul(v3_add(wrist_r, wrist_l), 0.5f);
        Proj g0 = project3d(v3_add(cc, rot_y({ -7.2f,  3.8f, 1.2f }, cy_c, cy_s)));
        Proj g1 = project3d(v3_add(cc, rot_y({ -7.2f, -3.2f, 3.0f }, cy_c, cy_s)));
        Proj g2 = project3d(v3_add(cc, rot_y({ +7.2f, -3.2f, 3.0f }, cy_c, cy_s)));
        Proj g3 = project3d(v3_add(cc, rot_y({ +7.2f,  3.8f, 1.2f }, cy_c, cy_s)));
        cmd_q[cmd_n++] = { CMD_CONSOLE, 0.25f * (g0.z + g1.z + g2.z + g3.z) + 2.5f,
                           { { g0.sx, g0.sy }, { g1.sx, g1.sy }, { g2.sx, g2.sy }, { g3.sx, g3.sy } },
                           0, 0, rgb565(0x5BFF1A), rgb565(0xFFD624), 0, 0, 0 };
    }

    bool talking   = (now_ms < speech_until_ms && st != ST_SLEEP && st != ST_ANNOYED);
    bool skeptical = (st == ST_GREET && poke_count >= 6 && poke_count <= 10);
    g_head_data = { head_w, hy_c, hy_s, hp_c, hp_s, hr_c, hr_s, st, talking, skeptical, mats };
    if (cmd_n < MAX_CMDS) cmd_q[cmd_n++] = { CMD_HEAD, ph_scr.z + 2.0f, {}, 0, 0, 0, 0, 0, 0, 0 };

    if (st == ST_SHOCK || st == ST_DAZED) {
        for (int i = 0; i < 3 && cmd_n < MAX_CMDS; i++) {
            float a = anim_t * 6.2f + (float)i * 2.0944f;
            Proj pp = project3d({ head_w.x + cosf(a) * 16.5f, head_w.y + 11.5f + sinf(anim_t * 9.0f + (float)i) * 2.5f, head_w.z + sinf(a) * 13.0f });
            cmd_q[cmd_n++] = { CMD_SPARK, pp.z, { { pp.sx, pp.sy }, {}, {}, {} }, (sinf(a) > 0.0f) ? 3.8f : 2.8f, 0,
                               (sinf(a) > 0.0f) ? mats.core_hi : mats.core_mid, 0, 0, 0, 0 };
        }
    } else if (st == ST_CHARGING || st == ST_SELF_CHARGE) {
        for (int i = 0; i < 2 && cmd_n < MAX_CMDS; i++) {
            float a = anim_t * 2.6f + (float)i * 3.14159f;
            Proj pp = project3d({ base_x + cosf(a) * 22.0f, 46.0f + sinf(anim_t * 4.0f + (float)i) * 5.0f, sinf(a) * 17.0f });
            cmd_q[cmd_n++] = { CMD_BOLT, pp.z, { { pp.sx, pp.sy }, {}, {}, {} }, 0, 0, (sinf(a) > 0.0f) ? mats.core_hi : mats.core_mid, 0, 0, 0, 0 };
        }
    }

    flush_render_queue(mats);

    for (int i = 0; i < 14; i++) {
        if (parts[i].life > 0.0f) {
            if (parts[i].kind >= 1) parts[i].v.y -= 95.0f * dt;
            parts[i].p = v3_add(parts[i].p, v3_mul(parts[i].v, dt));
            parts[i].life -= dt;
            if (parts[i].life > 0.0f) {
                Proj dp = project3d(parts[i].p);
                if (parts[i].kind == 1)      fill_circle(dp.sx, dp.sy, 1.5f, rgb565(0xB8F6FF));
                else if (parts[i].kind == 2) fill_circle(dp.sx, dp.sy, 1.4f, rgb565(0xFFD642));
                else                         fill_circle(dp.sx, dp.sy, (1.0f + parts[i].life * 3.0f) * dp.sc, rgb565(0x524A3E));
            }
        }
    }

    if (st == ST_SHOCK) apply_impact_glitch(now_ms);
    sync_subtitle_bar(now_ms);
}

// =====================================================================
// API PUBLICA, SUBTITULO MONTSERRAT 16 Y 15 DIALOGOS
// =====================================================================
bool init_exoboy_engine() {
    if (eb_ready) return true;
    size_t bytes = (size_t)EXOBOY_W * EXOBOY_H * 2;
    eb_fb = (uint16_t*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
    if (!eb_fb) return false;
    eb_bg = (uint16_t*)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM);
    memset(eb_fb, 0x00, bytes);
    if (eb_bg) memset(eb_bg, 0x00, bytes);
    draw_dst = eb_fb;
    bg_valid = false;

    eb_dsc.header.magic  = LV_IMAGE_HEADER_MAGIC;
    eb_dsc.header.cf     = LV_COLOR_FORMAT_RGB565;
    eb_dsc.header.w      = EXOBOY_W;
    eb_dsc.header.h      = EXOBOY_H;
    eb_dsc.header.stride = EXOBOY_W * 2;
    eb_dsc.data_size     = (uint32_t)bytes;
    eb_dsc.data          = (const uint8_t*)eb_fb;
    eb_ready = true;
    return true;
}

lv_obj_t * exoboy_attach_widget(lv_obj_t * parent_w_kin) {
    if (!eb_ready || !parent_w_kin) return NULL;

    eb_img = lv_image_create(parent_w_kin);
    lv_image_set_src(eb_img, &eb_dsc);
    lv_obj_set_pos(eb_img, 7, 16);
    lv_obj_clear_flag(eb_img, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_move_background(eb_img);

    // Barra de subtitulos grande y llamativa (38px, borde 2px, Montserrat 16 blanco puro)
    eb_sub_box = lv_obj_create(parent_w_kin);
    lv_obj_set_size(eb_sub_box, 366, 38);
    lv_obj_set_pos(eb_sub_box, 10, 178);
    lv_obj_set_style_bg_color(eb_sub_box, lv_color_hex(0x0B1620), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(eb_sub_box, 248, LV_PART_MAIN);
    lv_obj_set_style_border_color(eb_sub_box, lv_color_hex(0xFFB82E), LV_PART_MAIN);
    lv_obj_set_style_border_width(eb_sub_box, 2, LV_PART_MAIN);
    lv_obj_set_style_radius(eb_sub_box, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(eb_sub_box, 0, LV_PART_MAIN);
    lv_obj_clear_flag(eb_sub_box, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(eb_sub_box, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(eb_sub_box, LV_OBJ_FLAG_HIDDEN);

    eb_sub_bar = lv_obj_create(eb_sub_box);
    lv_obj_set_size(eb_sub_bar, 6, 34);
    lv_obj_set_pos(eb_sub_bar, 0, 0);
    lv_obj_set_style_bg_color(eb_sub_bar, lv_color_hex(0xFFB82E), LV_PART_MAIN);
    lv_obj_set_style_border_width(eb_sub_bar, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(eb_sub_bar, 0, LV_PART_MAIN);
    lv_obj_clear_flag(eb_sub_bar, LV_OBJ_FLAG_CLICKABLE);

    eb_sub_lbl = lv_label_create(eb_sub_box);
    lv_obj_set_size(eb_sub_lbl, 346, 22);
    lv_obj_set_pos(eb_sub_lbl, 12, 8);
    lv_label_set_text(eb_sub_lbl, "");
    lv_label_set_long_mode(eb_sub_lbl, LV_LABEL_LONG_CLIP);
    lv_obj_set_style_text_color(eb_sub_lbl, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_set_style_text_font(eb_sub_lbl, &lv_font_montserrat_16, LV_PART_MAIN);
    lv_obj_clear_flag(eb_sub_lbl, LV_OBJ_FLAG_CLICKABLE);

    return eb_img;
}

void exoboy_set_sats(int sats) { current_sats = sats; }

void exoboy_inspect_station(ExoStation station) {
    bored_s = 0.0f; greet_until_ms = 0; annoyed_until_ms = 0;
    active_station = station; station_arrived = false; station_announced = false; station_hold_until = 0;
    // Coordenadas ajustadas a CAM_FOCAL=376 para que quede exacto frente a cada panel
    switch (station) {
        case EXO_ST_PWR:  target_x = -80.0f; break;
        case EXO_ST_OSC:  target_x = -48.0f; break;
        case EXO_ST_TEMP: target_x = -24.0f; break;
        case EXO_ST_GNSS: target_x =  57.0f; break;
        case EXO_ST_RF:   target_x =  84.0f; break;
        default:          target_x =   0.0f; silent_patrol = false; break;
    }
}

void exoboy_poke() {
    uint32_t now = millis();
    bored_s = 0.0f; silent_patrol = false;
    if (now - last_poke_ms > 25000U) poke_count = 0;
    last_poke_ms = now;
    if (poke_count < 250) poke_count++;

    char buf[44];
    int batt = constrain((int)real_batt_pct, 0, 100);

    if (exhausted_latch) {
        greet_until_ms = now + 2600;
        set_speech("Dame un respiro, venias rapido.", 0xFFD624, 3000);
        return;
    }

    if (poke_count >= 15) {
        annoyed_until_ms = now + 10000U;
        greet_until_ms   = 0;
        if (poke_count == 15) set_speech("Ya estuvo, dejame trabajar.", 0xFF521A, 3800);
        else {
            static const char * busy[3] = { "Ocupado.", "Trabajando...", "..." };
            set_speech(busy[(poke_count - 16) % 3], 0xFF521A, 2200);
        }
        return;
    }

    greet_until_ms = now + 2800;
    switch (poke_count) {
        case 1:  snprintf(buf, sizeof(buf), "Todo bien. Bateria al %d%%.", batt); set_speech(buf, 0xFFB82E, 3200); break;
        case 2:  set_speech("Sistemas estables. Pendiente.", 0xFFB82E, 3200); break;
        case 3:  snprintf(buf, sizeof(buf), "Temperatura normal: %.1f C.", current_soc_temp); set_speech(buf, 0x38E8FF, 3200); break;
        case 4:  set_speech("Sin novedad. Yo vigilo.", 0xFFB82E, 3200); break;
        case 5:  snprintf(buf, sizeof(buf), "Sensores ok. %lu pasos hoy.", (unsigned long)kin_daily_steps); set_speech(buf, 0x5BFF1A, 3200); break;
        case 6:  set_speech("Todo bien ahi afuera?", 0xFFB82E, 3000); break;
        case 7:  set_speech("Sigo despierto. No duermo.", 0xFFB82E, 3200); break;
        case 8:  set_speech("Toca un panel para ver datos.", 0x38E8FF, 3200); break;
        case 9:  set_speech("La pantalla aguanta, calma.", 0xFFD624, 3200); break;
        case 10: set_speech("Emergencia o pasas lista?", 0xFFD624, 3200); break;
        case 11: set_speech("Oye, estoy vigilando sensores.", 0xFF991A, 3200); break;
        case 12: set_speech("Doce toques. Todo perfecto.", 0xFF991A, 3200); break;
        case 13: set_speech("No soy mascota, soy operador.", 0xFF771A, 3400); break;
        default: set_speech("Ultimo aviso. Estoy ocupado.", 0xFF521A, 3400); break;
    }
}

uint8_t exoboy_handle_tap(int lx, int ly) {
    // 1. LINTERNA grande (X: 212..256, Y: 20..136)
    if (lx >= 212 && lx <= 256 && ly >= 20 && ly <= 136) return EXO_ACT_TORCH_ON;

    // 2. Toque directo sobre el operador -> 15 dialogos
    if (fabsf((float)lx - last_op_sx) < 30.0f && (float)ly >= last_op_head_y && (float)ly <= last_op_feet_y) {
        exoboy_poke();
        return EXO_ACT_NONE;
    }

    silent_patrol = false;
    if (lx < 78)       { exoboy_inspect_station(EXO_ST_PWR);  return EXO_ACT_CTX_PMU;  }
    else if (lx < 128) { exoboy_inspect_station(EXO_ST_OSC);  return EXO_ACT_CTX_PMU;  }
    else if (lx < 162) { exoboy_inspect_station(EXO_ST_TEMP); return EXO_ACT_CTX_AUTO; }
    else if (lx < 212) {
        if (fabsf(op_x) > 4.0f || active_station != EXO_ST_NONE) {
            exoboy_inspect_station(EXO_ST_NONE);
            return EXO_ACT_CTX_AUTO;
        }
        exoboy_poke();
        return EXO_ACT_NONE;
    }
    else if (lx < 312) { exoboy_inspect_station(EXO_ST_GNSS); return EXO_ACT_CTX_ODO;  }
    else               { exoboy_inspect_station(EXO_ST_RF);   return EXO_ACT_CTX_RF;   }
}

uint8_t exoboy_handle_long_press(int lx, int ly) {
    if (lx >= 212 && lx <= 256 && ly >= 20 && ly <= 136) return EXO_ACT_OPEN_TOOLS;
    exoboy_trigger_shock();
    return EXO_ACT_NONE;
}

void exoboy_trigger_shock() {
    uint32_t now = millis();
    bored_s = 0.0f; active_station = EXO_ST_NONE; silent_patrol = false; annoyed_until_ms = 0;
    shock_start_ms = now; dazed_until_ms = now + 2800; osc_spike = 1.5f;
    set_speech("Golpe fuerte! Recalibrando...", 0xFF3333, 3200);
}

void exoboy_ui_tick(uint8_t runner_ctx, bool step_pulse, bool shock_pulse) {
    if (!eb_ready || !eb_img) return;
    uint32_t now = millis();
    if (shock_pulse) {
        shock_start_ms = now; dazed_until_ms = now + 2800; bored_s = 0.0f;
        active_station = EXO_ST_NONE; silent_patrol = false; annoyed_until_ms = 0; osc_spike = 1.5f;
        set_speech("Golpe fuerte! Recalibrando...", 0xFF3333, 3200);
    }
    static uint32_t last_render_ms = 0;
    if (now - last_render_ms < 20) return;
    last_render_ms = now;
    render_exoboy_frame(now, runner_ctx, step_pulse);
    lv_obj_invalidate(eb_img);
}