#ifdef SIMULATOR

#include <SDL2/SDL.h>
#include <lvgl.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

extern void setup();
extern void loop();

volatile int  g_sim_mouse_x = 0;
volatile int  g_sim_mouse_y = 0;
volatile bool g_sim_mouse_down = false;
volatile bool g_sim_boot_btn_low = false;
volatile int  g_sim_touch_count = 0;
volatile int  g_sim_touch_x[2] = {0, 0};
volatile int  g_sim_touch_y[2] = {0, 0};

static const int WATCH_W = 410;
static const int WATCH_H = 502;

static SDL_Window *   g_win = NULL;
static SDL_Renderer * g_ren = NULL;
static SDL_Texture *  g_tex = NULL;
static uint16_t       g_draw_buf[WATCH_W * WATCH_H];
static bool           g_need_present = true;

// Estado del pellizco sintetico calibrado a 1 nivel de Z
static bool     g_pinch_active = false;
static int      g_pinch_dir = 0; // +1 = acercar, -1 = alejar
static uint32_t g_pinch_start_ms = 0;
static uint32_t g_pinch_cooldown_until = 0;

static const int      PINCH_MIN_R       = 70;  // separacion base: 140 px
static const int      PINCH_MAX_R       = 100; // separacion final: 200 px (delta = 60 px)
static const uint32_t PINCH_HOLD_MS     = 45;  // tiempo quieto para fijar distancia inicial
static const uint32_t PINCH_SWEEP_MS    = 115; // recorrido corto para 1 nivel de Z
static const uint32_t PINCH_COOLDOWN_MS = 450; // absorbe inercia del touchpad

static void start_synthetic_pinch(int dir) {
    uint32_t now = SDL_GetTicks();
    if (g_pinch_active || now < g_pinch_cooldown_until) return;
    g_pinch_active = true;
    g_pinch_dir = dir;
    g_pinch_start_ms = now;
}

static uint32_t sim_tick_cb(void) {
    return SDL_GetTicks();
}

static void sim_flush_cb(lv_display_t * disp, const lv_area_t * area, uint8_t * px_map) {
    SDL_Rect r;
    r.x = area->x1;
    r.y = area->y1;
    r.w = area->x2 - area->x1 + 1;
    r.h = area->y2 - area->y1 + 1;

    SDL_UpdateTexture(g_tex, &r, px_map, r.w * 2);
    if (lv_display_flush_is_last(disp)) {
        g_need_present = true;
    }
    lv_display_flush_ready(disp);
}

static void map_mouse_to_watch(int mx, int my) {
    int ww = 0, wh = 0;
    SDL_GetWindowSize(g_win, &ww, &wh);
    if (ww <= 0 || wh <= 0) return;

    float scale = fminf((float)ww / (float)WATCH_W, (float)wh / (float)WATCH_H);
    if (scale <= 0.0f) return;

    float dst_w = (float)WATCH_W * scale;
    float dst_h = (float)WATCH_H * scale;
    float off_x = ((float)ww - dst_w) * 0.5f;
    float off_y = ((float)wh - dst_h) * 0.5f;

    int wx = (int)(((float)mx - off_x) / scale);
    int wy = (int)(((float)my - off_y) / scale);
    if (wx < 0) wx = 0;
    if (wx >= WATCH_W) wx = WATCH_W - 1;
    if (wy < 0) wy = 0;
    if (wy >= WATCH_H) wy = WATCH_H - 1;

    g_sim_mouse_x = wx;
    g_sim_mouse_y = wy;
}

static void sim_mouse_read_cb(lv_indev_t * indev, lv_indev_data_t * data) {
    (void)indev;
    if (g_pinch_active) {
        data->point.x = g_sim_touch_x[0];
        data->point.y = g_sim_touch_y[0];
        data->state = LV_INDEV_STATE_PRESSED;
        return;
    }
    data->point.x = g_sim_mouse_x;
    data->point.y = g_sim_mouse_y;
    data->state = g_sim_mouse_down ? LV_INDEV_STATE_PRESSED : LV_INDEV_STATE_RELEASED;
}

static void present_frame(void) {
    int rw = 0, rh = 0;
    SDL_GetRendererOutputSize(g_ren, &rw, &rh);
    if (rw <= 0 || rh <= 0) return;

    float scale = fminf((float)rw / (float)WATCH_W, (float)rh / (float)WATCH_H);
    SDL_Rect dst;
    dst.w = (int)((float)WATCH_W * scale);
    dst.h = (int)((float)WATCH_H * scale);
    dst.x = (rw - dst.w) / 2;
    dst.y = (rh - dst.h) / 2;

    SDL_SetRenderDrawColor(g_ren, 0, 0, 0, 255);
    SDL_RenderClear(g_ren);
    SDL_RenderCopy(g_ren, g_tex, NULL, &dst);

    if (g_sim_touch_count == 2) {
        SDL_SetRenderDrawColor(g_ren, 0, 229, 255, 255);
        for (int i = 0; i < 2; ++i) {
            int sx = dst.x + (int)((float)g_sim_touch_x[i] * scale);
            int sy = dst.y + (int)((float)g_sim_touch_y[i] * scale);
            SDL_Rect dot = { sx - 6, sy - 6, 13, 13 };
            SDL_RenderDrawRect(g_ren, &dot);
        }
    }

    SDL_RenderPresent(g_ren);
    g_need_present = false;
}

int main(void) {
    SDL_SetMainReady();
    if (SDL_Init(SDL_INIT_VIDEO) != 0) {
        printf("SDL_Init error: %s\n", SDL_GetError());
        return 1;
    }

    SDL_SetHint(SDL_HINT_RENDER_SCALE_QUALITY, "1");

    g_win = SDL_CreateWindow(
        "Exosys OS Sim (Trackpad/Alt+Drag = Zoom | Der/ESC = Back | Ctrl+0 = 1:1)",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        615, 753,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE
    );
    SDL_SetWindowMinimumSize(g_win, 205, 251);

    g_ren = SDL_CreateRenderer(g_win, -1, SDL_RENDERER_ACCELERATED | SDL_RENDERER_PRESENTVSYNC);
    if (!g_ren) g_ren = SDL_CreateRenderer(g_win, -1, SDL_RENDERER_SOFTWARE);
    g_tex = SDL_CreateTexture(g_ren, SDL_PIXELFORMAT_RGB565, SDL_TEXTUREACCESS_STREAMING, WATCH_W, WATCH_H);

    lv_init();
    lv_tick_set_cb(sim_tick_cb);

    lv_display_t * disp = lv_display_create(WATCH_W, WATCH_H);
    lv_display_set_color_format(disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(disp, g_draw_buf, NULL, sizeof(g_draw_buf), LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(disp, sim_flush_cb);

    lv_indev_t * mouse = lv_indev_create();
    lv_indev_set_type(mouse, LV_INDEV_TYPE_POINTER);
    lv_indev_set_read_cb(mouse, sim_mouse_read_cb);

    setup();

    bool running = true;
    bool boot_key_held = false;
    bool boot_mouse_held = false;
    bool boot_pulse_pending = false;
    int  prev_touch_cnt = 0;

    while (running) {
        SDL_Event ev;
        while (SDL_PollEvent(&ev)) {
            if (ev.type == SDL_QUIT) {
                running = false;
            } else if (ev.type == SDL_WINDOWEVENT) {
                if (ev.window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
                    ev.window.event == SDL_WINDOWEVENT_RESIZED ||
                    ev.window.event == SDL_WINDOWEVENT_EXPOSED) {
                    g_need_present = true;
                }
            } else if (ev.type == SDL_MOUSEMOTION) {
                map_mouse_to_watch(ev.motion.x, ev.motion.y);
            } else if (ev.type == SDL_MOUSEBUTTONDOWN) {
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    map_mouse_to_watch(ev.button.x, ev.button.y);
                    g_sim_mouse_down = true;
                } else if (ev.button.button == SDL_BUTTON_RIGHT || ev.button.button == SDL_BUTTON_X1) {
                    boot_pulse_pending = true;
                    boot_mouse_held = true;
                }
            } else if (ev.type == SDL_MOUSEBUTTONUP) {
                if (ev.button.button == SDL_BUTTON_LEFT) {
                    map_mouse_to_watch(ev.button.x, ev.button.y);
                    g_sim_mouse_down = false;
                } else if (ev.button.button == SDL_BUTTON_RIGHT || ev.button.button == SDL_BUTTON_X1) {
                    boot_mouse_held = false;
                }
            } else if (ev.type == SDL_MOUSEWHEEL) {
                if (ev.wheel.y > 0) start_synthetic_pinch(+1);
                else if (ev.wheel.y < 0) start_synthetic_pinch(-1);
            } else if (ev.type == SDL_KEYDOWN) {
                SDL_Keycode k = ev.key.keysym.sym;
                if (k == SDLK_ESCAPE || k == SDLK_BACKSPACE) {
                    if (!ev.key.repeat) boot_pulse_pending = true;
                    boot_key_held = true;
                } else if (k == SDLK_PLUS || k == SDLK_EQUALS || k == SDLK_KP_PLUS) {
                    if (!ev.key.repeat) start_synthetic_pinch(+1);
                } else if (k == SDLK_MINUS || k == SDLK_KP_MINUS) {
                    if (!ev.key.repeat) start_synthetic_pinch(-1);
                } else if ((ev.key.keysym.mod & KMOD_CTRL) && (k == SDLK_0 || k == SDLK_KP_0)) {
                    SDL_RestoreWindow(g_win);
                    SDL_SetWindowSize(g_win, WATCH_W, WATCH_H);
                    g_need_present = true;
                }
            } else if (ev.type == SDL_KEYUP) {
                if (ev.key.keysym.sym == SDLK_ESCAPE || ev.key.keysym.sym == SDLK_BACKSPACE) {
                    boot_key_held = false;
                }
            }
        }

        bool alt_held = (SDL_GetModState() & KMOD_ALT) != 0;
        if (g_pinch_active) {
            uint32_t elapsed = SDL_GetTicks() - g_pinch_start_ms;
            if (elapsed >= (PINCH_HOLD_MS + PINCH_SWEEP_MS)) {
                g_pinch_active = false;
                g_sim_touch_count = 0;
                g_pinch_cooldown_until = SDL_GetTicks() + PINCH_COOLDOWN_MS;
            } else {
                float t = (elapsed <= PINCH_HOLD_MS) ? 0.0f : (float)(elapsed - PINCH_HOLD_MS) / (float)PINCH_SWEEP_MS;
                if (t > 1.0f) t = 1.0f;
                int span = PINCH_MAX_R - PINCH_MIN_R;
                int r = (g_pinch_dir > 0) ? (PINCH_MIN_R + (int)(t * (float)span))
                                          : (PINCH_MAX_R - (int)(t * (float)span));
                g_sim_touch_count = 2;
                g_sim_touch_x[0] = (WATCH_W / 2) - r;
                g_sim_touch_y[0] = (WATCH_H / 2);
                g_sim_touch_x[1] = (WATCH_W / 2) + r;
                g_sim_touch_y[1] = (WATCH_H / 2);
            }
        } else if (g_sim_mouse_down && alt_held) {
            g_sim_touch_count = 2;
            g_sim_touch_x[0] = g_sim_mouse_x;
            g_sim_touch_y[0] = g_sim_mouse_y;
            g_sim_touch_x[1] = (WATCH_W - 1) - g_sim_mouse_x;
            g_sim_touch_y[1] = (WATCH_H - 1) - g_sim_mouse_y;
        } else if (g_sim_mouse_down) {
            g_sim_touch_count = 1;
            g_sim_touch_x[0] = g_sim_mouse_x;
            g_sim_touch_y[0] = g_sim_mouse_y;
        } else {
            g_sim_touch_count = 0;
        }

        if (g_sim_touch_count == 2 || prev_touch_cnt == 2) {
            g_need_present = true;
        }
        prev_touch_cnt = g_sim_touch_count;

        if (boot_pulse_pending) {
            g_sim_boot_btn_low = true;
            boot_pulse_pending = false;
        } else {
            g_sim_boot_btn_low = (boot_key_held || boot_mouse_held);
        }

        loop();

        if (g_need_present) {
            present_frame();
        }
    }

    SDL_DestroyTexture(g_tex);
    SDL_DestroyRenderer(g_ren);
    SDL_DestroyWindow(g_win);
    SDL_Quit();
    return 0;
}

#endif // SIMULATOR