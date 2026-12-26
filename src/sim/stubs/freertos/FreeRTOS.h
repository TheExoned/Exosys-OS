#pragma once
#include <SDL2/SDL.h>
#include <stdint.h>
#include <stdlib.h>

#ifdef __cplusplus
#include <atomic>
typedef std::atomic<int> portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux)      do { while ((mux)->exchange(1, std::memory_order_acquire)) {} } while (0)
#define portEXIT_CRITICAL(mux)       do { (mux)->store(0, std::memory_order_release); } while (0)
#define portENTER_CRITICAL_ISR(mux)  portENTER_CRITICAL(mux)
#define portEXIT_CRITICAL_ISR(mux)   portEXIT_CRITICAL(mux)
#else
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux)      ((void)(mux))
#define portEXIT_CRITICAL(mux)       ((void)(mux))
#define portENTER_CRITICAL_ISR(mux)  ((void)(mux))
#define portEXIT_CRITICAL_ISR(mux)   ((void)(mux))
#endif

typedef void* SemaphoreHandle_t;
typedef void* TaskHandle_t;
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;

#define portMAX_DELAY      0xFFFFFFFFUL
#define pdTRUE             1
#define pdFALSE            0
#define pdPASS             1
#define pdFAIL             0
#define portTICK_PERIOD_MS 1
#define tskIDLE_PRIORITY   0
#define pdMS_TO_TICKS(ms)  (ms)

static inline SemaphoreHandle_t xSemaphoreCreateMutex(void) {
    return (SemaphoreHandle_t)SDL_CreateMutex();
}
static inline SemaphoreHandle_t xSemaphoreCreateRecursiveMutex(void) {
    return (SemaphoreHandle_t)SDL_CreateMutex();
}
static inline SemaphoreHandle_t xSemaphoreCreateBinary(void) {
    return (SemaphoreHandle_t)SDL_CreateMutex();
}
static inline BaseType_t xSemaphoreTake(SemaphoreHandle_t s, TickType_t ticks) {
    if (!s) return pdFALSE;
    if (ticks == portMAX_DELAY) return (SDL_LockMutex((SDL_mutex*)s) == 0) ? pdTRUE : pdFALSE;
    if (ticks == 0) return (SDL_TryLockMutex((SDL_mutex*)s) == 0) ? pdTRUE : pdFALSE;
    uint32_t start = SDL_GetTicks();
    while (SDL_TryLockMutex((SDL_mutex*)s) != 0) {
        if ((SDL_GetTicks() - start) >= ticks) return pdFALSE;
        SDL_Delay(1);
    }
    return pdTRUE;
}
static inline BaseType_t xSemaphoreGive(SemaphoreHandle_t s) {
    if (!s) return pdFALSE;
    return (SDL_UnlockMutex((SDL_mutex*)s) == 0) ? pdTRUE : pdFALSE;
}
static inline BaseType_t xSemaphoreTakeRecursive(SemaphoreHandle_t s, TickType_t ticks) {
    return xSemaphoreTake(s, ticks);
}
static inline BaseType_t xSemaphoreGiveRecursive(SemaphoreHandle_t s) {
    return xSemaphoreGive(s);
}

#ifdef __cplusplus
struct SimTaskCtrl {
    void (*fn)(void*);
    void* arg;
    SDL_mutex* mtx;
    SDL_cond* cond;
    uint32_t notify_count;
};

inline thread_local SimTaskCtrl* g_sim_current_task = nullptr;

static inline int SDLCALL _sim_task_trampoline(void* data) {
    SimTaskCtrl* t = (SimTaskCtrl*)data;
    g_sim_current_task = t;
    if (t && t->fn) {
        t->fn(t->arg);
    }
    return 0;
}

static inline BaseType_t xTaskCreate(void (*fn)(void*), const char* name, uint32_t, void* arg, UBaseType_t, TaskHandle_t* out) {
    SimTaskCtrl* t = new SimTaskCtrl{ fn, arg, SDL_CreateMutex(), SDL_CreateCond(), 0 };
    if (out) *out = (TaskHandle_t)t;
    SDL_Thread* th = SDL_CreateThread(_sim_task_trampoline, name ? name : "sim_task", t);
    if (!th) {
        SDL_DestroyCond(t->cond);
        SDL_DestroyMutex(t->mtx);
        delete t;
        if (out) *out = nullptr;
        return pdFAIL;
    }
    SDL_DetachThread(th);
    return pdPASS;
}

static inline BaseType_t xTaskCreatePinnedToCore(void (*fn)(void*), const char* name, uint32_t stack, void* arg, UBaseType_t prio, TaskHandle_t* out, BaseType_t) {
    return xTaskCreate(fn, name, stack, arg, prio, out);
}

static inline BaseType_t xTaskNotifyGive(TaskHandle_t h) {
    SimTaskCtrl* t = (SimTaskCtrl*)h;
    if (!t) return pdFALSE;
    SDL_LockMutex(t->mtx);
    t->notify_count++;
    SDL_CondSignal(t->cond);
    SDL_UnlockMutex(t->mtx);
    return pdTRUE;
}

static inline uint32_t ulTaskNotifyTake(BaseType_t xClearCountOnExit, TickType_t xTicksToWait) {
    SimTaskCtrl* t = g_sim_current_task;
    if (!t) {
        if (xTicksToWait > 0 && xTicksToWait < 1000) SDL_Delay(xTicksToWait);
        return 0;
    }
    SDL_LockMutex(t->mtx);
    if (t->notify_count == 0 && xTicksToWait > 0) {
        if (xTicksToWait == portMAX_DELAY) {
            SDL_CondWait(t->cond, t->mtx);
        } else {
            SDL_CondWaitTimeout(t->cond, t->mtx, xTicksToWait);
        }
    }
    uint32_t prev = t->notify_count;
    if (prev > 0) {
        if (xClearCountOnExit) t->notify_count = 0;
        else t->notify_count--;
    }
    SDL_UnlockMutex(t->mtx);
    return prev;
}

static inline TaskHandle_t xTaskGetCurrentTaskHandle(void) {
    return (TaskHandle_t)g_sim_current_task;
}
#endif

static inline void vTaskDelay(TickType_t ms) { SDL_Delay(ms); }
static inline void vTaskDelete(TaskHandle_t) {}
