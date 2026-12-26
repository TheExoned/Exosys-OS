#include "UiMorph.h"
#include "ToolsEngine.h"

#if defined(ESP_PLATFORM) && !defined(SIMULATOR)
#include <LilyGoLib.h>
extern LilyGoUltra& instance;
extern int hub_get_master_brightness();
#endif

struct MorphEntry {
    lv_obj_t * from_scr;
    lv_obj_t * to_scr;
};

struct ZChild {
    lv_obj_t * obj;
    int16_t    dx;
    int16_t    dy;
};

enum PhaseKind : uint8_t {
    PH_NONE      = 0,
    PH_OPEN_OUT  = 1,
    PH_OPEN_IN   = 2,
    PH_CLOSE_OUT = 3,
    PH_CLOSE_IN  = 4
};

static constexpr int     MAX_MORPH_DEPTH = 4;
static constexpr int     MAX_Z_CHILDREN  = 28;
static constexpr int32_t DIM_FLOOR       = 140;

static MorphEntry morph_stack[MAX_MORPH_DEPTH];
static int        morph_sp = 0;

static ZChild     z_children[MAX_Z_CHILDREN];
static int        z_count  = 0;
static lv_obj_t * z_scr    = NULL;

static int        anim_token      = 0;
static PhaseKind  phase           = PH_NONE;
static lv_obj_t * pending_from    = NULL;
static lv_obj_t * pending_dst     = NULL;
static void     (*pending_load_cb)(void) = NULL;

// =====================================================================
// OBTURADOR AMOLED (BRILLO HARDWARE EN ESP32-S3 | VELO NEGRO EN PC_SIM)
// =====================================================================
#if defined(ESP_PLATFORM) && !defined(SIMULATOR)
static int last_hw_brt = -1;

static void apply_dim_level(int32_t level) {
    if (tools_is_optic_active() || tools_is_alert_active()) return;
    if (level < DIM_FLOOR) level = DIM_FLOOR;
    if (level > 1000)      level = 1000;

    int master  = hub_get_master_brightness();
    if (master < 10) master = 10;

    int target  = (level >= 995) ? master : ((master * (int)level) / 1000);
    int floor_b = (master > 12) ? 10 : master;
    if (target < floor_b) target = floor_b;

    if (target != last_hw_brt) {
        last_hw_brt = target;
        instance.setBrightness(target);
    }
}

static void reset_dim_cache() { last_hw_brt = -1; }
#else
static lv_obj_t * dim_veil = NULL;

static void ensure_dim_veil() {
    if (dim_veil != NULL) return;
    dim_veil = lv_obj_create(lv_layer_top());
    lv_obj_set_size(dim_veil, LV_PCT(100), LV_PCT(100));
    lv_obj_set_pos(dim_veil, 0, 0);
    lv_obj_set_style_bg_color(dim_veil, lv_color_black(), LV_PART_MAIN);
    lv_obj_set_style_bg_opa(dim_veil, 0, LV_PART_MAIN);
    lv_obj_set_style_border_width(dim_veil, 0, LV_PART_MAIN);
    lv_obj_set_style_radius(dim_veil, 0, LV_PART_MAIN);
    lv_obj_set_style_pad_all(dim_veil, 0, LV_PART_MAIN);
    lv_obj_remove_flag(dim_veil, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(dim_veil, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_flag(dim_veil, LV_OBJ_FLAG_HIDDEN);
}

static void apply_dim_level(int32_t level) {
    ensure_dim_veil();
    if (level < 0)    level = 0;
    if (level > 1000) level = 1000;

    if (level >= 995) {
        lv_obj_set_style_bg_opa(dim_veil, 0, LV_PART_MAIN);
        lv_obj_add_flag(dim_veil, LV_OBJ_FLAG_HIDDEN);
        return;
    }
    int32_t opa = ((1000 - level) * 255) / 1000;
    if (opa < 0)   opa = 0;
    if (opa > 235) opa = 235;
    lv_obj_remove_flag(dim_veil, LV_OBJ_FLAG_HIDDEN);
    lv_obj_move_foreground(dim_veil);
    lv_obj_set_style_bg_opa(dim_veil, (lv_opa_t)opa, LV_PART_MAIN);
}

static void reset_dim_cache() {}
#endif

// =====================================================================
// CONVERGENCIA RADIAL EN EJE Z (SIN ESCALADO DE BITMAPS)
// =====================================================================
static void cancel_morph();

static void morph_scr_del_cb(lv_event_t * e) {
    lv_obj_t * dead = (lv_obj_t *)lv_event_get_target(e);
    if (dead == z_scr) {
        z_scr   = NULL;
        z_count = 0;
        cancel_morph();
    }
    if (dead == pending_dst)  pending_dst  = NULL;
    if (dead == pending_from) pending_from = NULL;

    for (int i = 0; i < morph_sp; i++) {
        if (morph_stack[i].from_scr == dead) morph_stack[i].from_scr = NULL;
        if (morph_stack[i].to_scr   == dead) morph_stack[i].to_scr   = NULL;
    }
}

static void watch_scr_delete(lv_obj_t * scr) {
    if (!scr) return;
    lv_obj_remove_event_cb(scr, morph_scr_del_cb);
    lv_obj_add_event_cb(scr, morph_scr_del_cb, LV_EVENT_DELETE, NULL);
}

static void reset_z_transforms() {
    if (z_scr != NULL) {
        for (int i = 0; i < z_count; i++) {
            if (z_children[i].obj) {
                lv_obj_set_style_translate_x(z_children[i].obj, 0, LV_PART_MAIN);
                lv_obj_set_style_translate_y(z_children[i].obj, 0, LV_PART_MAIN);
            }
        }
    }
    z_count = 0;
    z_scr   = NULL;
}

static void capture_z_children(lv_obj_t * scr, int32_t scale_pct) {
    reset_z_transforms();
    if (!scr) return;

    int32_t sw = lv_display_get_horizontal_resolution(NULL);
    int32_t sh = lv_display_get_vertical_resolution(NULL);
    if (sw <= 0) sw = 410;
    if (sh <= 0) sh = 502;

    int32_t cx       = sw / 2;
    int32_t cy       = sh / 2;
    int32_t max_area = (sw * sh) / 3; // Omite lienzos pesados (ExoBoy, mapa, protector)

    uint32_t total = lv_obj_get_child_count(scr);
    for (uint32_t i = 0; i < total; i++) {
        lv_obj_t * c = lv_obj_get_child(scr, (int32_t)i);
        if (!c || lv_obj_has_flag(c, LV_OBJ_FLAG_HIDDEN)) continue;
        lv_obj_set_style_translate_x(c, 0, LV_PART_MAIN);
        lv_obj_set_style_translate_y(c, 0, LV_PART_MAIN);
    }
    lv_obj_update_layout(scr);

    for (uint32_t i = 0; i < total && z_count < MAX_Z_CHILDREN; i++) {
        lv_obj_t * c = lv_obj_get_child(scr, (int32_t)i);
        if (!c || lv_obj_has_flag(c, LV_OBJ_FLAG_HIDDEN)) continue;

        lv_area_t a;
        lv_obj_get_coords(c, &a);
        int32_t cw = a.x2 - a.x1 + 1;
        int32_t ch = a.y2 - a.y1 + 1;
        if (cw <= 0 || ch <= 0) continue;
        if ((cw * ch) > max_area) continue;
        if (cw >= sw - 20 && ch >= sh - 20) continue;

        int32_t wx = (a.x1 + a.x2) / 2;
        int32_t wy = (a.y1 + a.y2) / 2;
        int32_t dx = ((wx - cx) * scale_pct) / 100;
        int32_t dy = ((wy - cy) * scale_pct) / 100;

        if (dx < -24) dx = -24;
        if (dx >  24) dx =  24;
        if (dy < -32) dy = -32;
        if (dy >  32) dy =  32;

        if (a.x1 + dx < 2)      dx = 2 - a.x1;
        if (a.x2 + dx > sw - 2) dx = (sw - 2) - a.x2;
        if (a.y1 + dy < 2)      dy = 2 - a.y1;
        if (a.y2 + dy > sh - 2) dy = (sh - 2) - a.y2;

        if (dx == 0 && dy == 0) continue;
        z_children[z_count++] = { c, (int16_t)dx, (int16_t)dy };
    }

    z_scr = scr;
    watch_scr_delete(scr);
}

static void push_history(lv_obj_t * prev, lv_obj_t * next) {
    if (!prev || !next || next == prev) return;
    watch_scr_delete(prev);
    watch_scr_delete(next);
    MorphEntry entry = { prev, next };
    if (morph_sp < MAX_MORPH_DEPTH) {
        morph_stack[morph_sp++] = entry;
    } else {
        for (int i = 1; i < MAX_MORPH_DEPTH; i++) morph_stack[i - 1] = morph_stack[i];
        morph_stack[MAX_MORPH_DEPTH - 1] = entry;
    }
}

static void z_anim_exec(void * var, int32_t t) {
    (void)var;
    bool outgoing = (phase == PH_OPEN_OUT || phase == PH_CLOSE_OUT);

    int32_t dim = outgoing
        ? (1000 - (((1000 - DIM_FLOOR) * t) / 1000))
        : (DIM_FLOOR + (((1000 - DIM_FLOOR) * t) / 1000));
    apply_dim_level(dim);

    int32_t k = outgoing ? t : (1000 - t);
    for (int i = 0; i < z_count; i++) {
        lv_obj_t * c = z_children[i].obj;
        if (!c) continue;
        lv_obj_set_style_translate_x(c, (z_children[i].dx * k) / 1000, LV_PART_MAIN);
        lv_obj_set_style_translate_y(c, (z_children[i].dy * k) / 1000, LV_PART_MAIN);
    }
}

static void z_anim_done(lv_anim_t * a);

static void start_z_phase(PhaseKind next_phase, lv_obj_t * scr, int32_t scale_pct,
                          uint32_t dur_ms, lv_anim_path_cb_t path_cb) {
    phase = next_phase;
    capture_z_children(scr, scale_pct);
    z_anim_exec(&anim_token, 0);

    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, &anim_token);
    lv_anim_set_values(&a, 0, 1000);
    lv_anim_set_duration(&a, dur_ms);
    lv_anim_set_path_cb(&a, path_cb);
    lv_anim_set_exec_cb(&a, z_anim_exec);
    lv_anim_set_completed_cb(&a, z_anim_done);
    lv_anim_start(&a);
}

static void z_anim_done(lv_anim_t * a) {
    (void)a;

    if (phase == PH_OPEN_OUT) {
        reset_z_transforms();
        lv_obj_t * prev  = pending_from;
        void (*cb)(void) = pending_load_cb;
        pending_from     = NULL;
        pending_load_cb  = NULL;

        if (cb) cb();
        lv_obj_t * next = lv_scr_act();
        push_history(prev, next);
        start_z_phase(PH_OPEN_IN, next, -14, 155, lv_anim_path_ease_out);

    } else if (phase == PH_CLOSE_OUT) {
        reset_z_transforms();
        lv_obj_t * dst = pending_dst;
        pending_dst    = NULL;
        if (dst) lv_scr_load(dst);
        start_z_phase(PH_CLOSE_IN, lv_scr_act(), -6, 130, lv_anim_path_ease_out);

    } else {
        reset_z_transforms();
        apply_dim_level(1000);
        reset_dim_cache();
        phase = PH_NONE;
    }
}

static void cancel_morph() {
    lv_anim_delete(&anim_token, NULL);
    reset_z_transforms();
    pending_from    = NULL;
    pending_dst     = NULL;
    pending_load_cb = NULL;
    apply_dim_level(1000);
    reset_dim_cache();
    phase = PH_NONE;
}

void ui_morph_open(lv_obj_t * from_btn, lv_color_t accent,
                   void (*load_target_cb)(void), const char * splash_label) {
    (void)from_btn;
    (void)accent;
    (void)splash_label;
    if (!load_target_cb) return;
    if (phase != PH_NONE) cancel_morph();

    lv_obj_t * prev = lv_scr_act();
    if (!prev) {
        load_target_cb();
        return;
    }

    watch_scr_delete(prev);
    pending_from    = prev;
    pending_load_cb = load_target_cb;

    start_z_phase(PH_OPEN_OUT, prev, 7, 55, lv_anim_path_ease_in);
}

void ui_morph_play_close() {
    lv_obj_t * dst = lv_scr_act();
    if (phase != PH_NONE) cancel_morph();

    if (morph_sp > 0) {
        MorphEntry & top = morph_stack[morph_sp - 1];
        if (top.from_scr == dst && top.to_scr != NULL && top.to_scr != dst) {
            lv_obj_t * leaving = top.to_scr;
            morph_sp--;

            pending_dst = dst;
            watch_scr_delete(dst);
            watch_scr_delete(leaving);

            lv_scr_load(leaving);
            start_z_phase(PH_CLOSE_OUT, leaving, -11, 60, lv_anim_path_ease_in);
            return;
        }
    }

    start_z_phase(PH_CLOSE_IN, dst, -8, 135, lv_anim_path_ease_out);
}

void ui_morph_clear_stack() {
    morph_sp = 0;
}

bool ui_morph_is_active() {
    return (phase != PH_NONE);
}

// =====================================================================
// TOQUE ELASTICO COMPARTIDO (MICRO-COMPRESION + REBOTE OVERSHOOT)
// =====================================================================
static bool                      feel_inited = false;
static lv_style_t                style_feel_base;
static lv_style_t                style_feel_prs;
static lv_style_transition_dsc_t trans_feel_rel;
static lv_style_transition_dsc_t trans_feel_prs;

static const lv_style_prop_t feel_props[] = {
    LV_STYLE_TRANSFORM_WIDTH,
    LV_STYLE_TRANSFORM_HEIGHT,
    LV_STYLE_PROP_INV
};

void ui_attach_press_feel(lv_obj_t * obj) {
    if (!obj) return;
    if (!feel_inited) {
        lv_style_transition_dsc_init(&trans_feel_rel, feel_props, lv_anim_path_overshoot, 140, 0, NULL);
        lv_style_transition_dsc_init(&trans_feel_prs, feel_props, lv_anim_path_ease_out,   65, 0, NULL);

        lv_style_init(&style_feel_base);
        lv_style_set_transition(&style_feel_base, &trans_feel_rel);

        lv_style_init(&style_feel_prs);
        lv_style_set_transform_width(&style_feel_prs,  -6);
        lv_style_set_transform_height(&style_feel_prs, -4);
        lv_style_set_transition(&style_feel_prs, &trans_feel_prs);

        feel_inited = true;
    }
    lv_obj_add_style(obj, &style_feel_base, LV_PART_MAIN);
    lv_obj_add_style(obj, &style_feel_prs,  (lv_style_selector_t)(LV_PART_MAIN | LV_STATE_PRESSED));
}

// =====================================================================
// SCROLL WEAR OS (TAMBOR CON COMPRESION, ATENUACION Y SNAP CENTRAL)
// =====================================================================
static void update_wear_scroll_items(lv_obj_t * cont) {
    if (!cont) return;

    lv_area_t ca;
    lv_obj_get_coords(cont, &ca);
    int32_t ch = ca.y2 - ca.y1 + 1;
    if (ch <= 40) return;

    int32_t cy     = (ca.y1 + ca.y2) / 2;
    int32_t half_h = ch / 2;
    if (half_h < 1) half_h = 1;

    uint32_t cnt = lv_obj_get_child_count(cont);
    for (uint32_t i = 0; i < cnt; i++) {
        lv_obj_t * item = lv_obj_get_child(cont, (int32_t)i);
        if (!item || lv_obj_has_flag(item, LV_OBJ_FLAG_HIDDEN)) continue;

        lv_area_t ia;
        lv_obj_get_coords(item, &ia);
        if (ia.y2 < ca.y1 - 48 || ia.y1 > ca.y2 + 48) continue;

        int32_t iy   = (ia.y1 + ia.y2) / 2;
        int32_t dist = (iy >= cy) ? (iy - cy) : (cy - iy);
        if (dist > half_h) dist = half_h;

        // Curva hibrida: empieza a curvar al salir del centro y acelera en bordes
        int32_t norm     = (dist * 1000) / half_h;
        int32_t quad     = (norm * norm) / 1000;
        int32_t curve    = (norm * 350 + quad * 650) / 1000;

        int32_t shrink_w = -(curve * 42) / 1000; // Hasta -42px por lado (-84px total)
        int32_t shrink_h = -(curve * 6)  / 1000; // Hasta -6px por lado (-12px total)
        int32_t opa_val  = 255 - ((curve * 200) / 1000); // 255 -> 55
        if (opa_val < 55)  opa_val = 55;
        if (opa_val > 255) opa_val = 255;
        lv_opa_t opa = (lv_opa_t)opa_val;

        lv_obj_set_style_transform_width(item,  shrink_w, LV_PART_MAIN);
        lv_obj_set_style_transform_height(item, shrink_h, LV_PART_MAIN);
        lv_obj_set_style_text_opa(item, opa, LV_PART_MAIN);

        if (lv_obj_get_style_bg_opa(item, LV_PART_MAIN) > 0) {
            lv_obj_set_style_bg_opa(item, opa, LV_PART_MAIN);
        }
        if (lv_obj_get_style_border_width(item, LV_PART_MAIN) > 0) {
            lv_obj_set_style_border_opa(item, opa, LV_PART_MAIN);
        }
    }
}

static void wear_scroll_event_cb(lv_event_t * e) {
    update_wear_scroll_items((lv_obj_t *)lv_event_get_target(e));
}

void ui_attach_wear_scroll(lv_obj_t * scroll_cont) {
    if (!scroll_cont) return;

    // Formato de tambor: filas separadas, aire arriba/abajo y snap al centro
    lv_obj_set_style_pad_row(scroll_cont, 10, LV_PART_MAIN);
    lv_obj_set_style_pad_top(scroll_cont, 64, LV_PART_MAIN);
    lv_obj_set_style_pad_bottom(scroll_cont, 64, LV_PART_MAIN);
    lv_obj_set_style_pad_hor(scroll_cont, 12, LV_PART_MAIN);
    lv_obj_set_flex_align(scroll_cont, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_scroll_snap_y(scroll_cont, LV_SCROLL_SNAP_CENTER);
    lv_obj_set_scrollbar_mode(scroll_cont, LV_SCROLLBAR_MODE_OFF);

    lv_obj_remove_event_cb(scroll_cont, wear_scroll_event_cb);
    lv_obj_add_event_cb(scroll_cont, wear_scroll_event_cb, LV_EVENT_SCROLL, NULL);
    lv_obj_add_event_cb(scroll_cont, wear_scroll_event_cb, LV_EVENT_SIZE_CHANGED, NULL);
    lv_obj_update_layout(scroll_cont);
    update_wear_scroll_items(scroll_cont);
}