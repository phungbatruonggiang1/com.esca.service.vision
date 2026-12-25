/* The vision plugin ABI (SDD-32 FR02), version 1. A plugin is a shared
 * object exporting esca_vision_plugin_v1(); esca-vision-worker loads it in a
 * process of its own per pipeline, so a crash takes down one pipeline only
 * (QA03). Frames arrive as NV12: on the Jetson an NVMM dmabuf, elsewhere a
 * memfd, both also mapped for the CPU. Coordinates out are normalised 0..1. */
#ifndef ESCA_VISION_PLUGIN_H
#define ESCA_VISION_PLUGIN_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ESCA_VISION_PLUGIN_ABI 1
#define ESCA_VISION_MAX_OBJECTS 128
#define ESCA_VISION_MAX_LANES 8
#define ESCA_VISION_MAX_LANE_POINTS 16

typedef struct {
    uint64_t seq, ts_ns;
    uint32_t width, height, stride, offset_uv, fourcc, bytes;
    int fd;              /* dmabuf or memfd; valid during process() */
    const uint8_t *data; /* the same bytes mapped for the CPU, or NULL */
} esca_frame;

typedef struct {
    char cls[32];
    float score, x, y, w, h;
} esca_object;

typedef struct {
    uint32_t id, n;
    float pts[ESCA_VISION_MAX_LANE_POINTS][2]; /* near to far */
} esca_lane;

typedef struct {
    uint32_t abi;
    const char *name, *kind, *version; /* kind: adas, general, any */
    /* options is JSON; on failure return NULL and write the reason to err. */
    void *(*create)(const char *options, char *err, size_t errlen);
    /* 0 on success; *nobjs and *nlanes are capacities in, counts out. */
    int (*process)(void *self, const esca_frame *frame, esca_object *objs, uint32_t *nobjs, esca_lane *lanes, uint32_t *nlanes);
    void (*destroy)(void *self);
} esca_vision_plugin;

typedef const esca_vision_plugin *(*esca_vision_plugin_entry)(void);
const esca_vision_plugin *esca_vision_plugin_v1(void);

#ifdef __cplusplus
}
#endif

#endif
