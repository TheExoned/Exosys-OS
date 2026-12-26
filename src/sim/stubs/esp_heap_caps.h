#pragma once
#include <stdlib.h>
#include <stddef.h>

#define MALLOC_CAP_SPIRAM   0
#define MALLOC_CAP_INTERNAL 0
#define MALLOC_CAP_8BIT     0

static inline void* heap_caps_malloc(size_t size, int) { return malloc(size); }
static inline void* heap_caps_calloc(size_t n, size_t size, int) { return calloc(n, size); }
static inline void* heap_caps_realloc(void* ptr, size_t size, int) { return realloc(ptr, size); }
static inline void  heap_caps_free(void* ptr) { free(ptr); }