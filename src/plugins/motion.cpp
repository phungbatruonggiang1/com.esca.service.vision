// "motion": moving regions by frame differencing on the luma plane, a 32×18
// grid, for the general pipeline when no model is installed.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include <nlohmann/json.hpp>

#include "esca/vision/plugin.h"

namespace {
struct Motion {
    int gw = 32, gh = 18;
    double threshold = 12; // mean absolute luma change per cell
    std::vector<double> prev;
};

void *create(const char *options, char *err, size_t n)
{
    auto *m = new Motion;
    try {
        const auto j = nlohmann::json::parse(options && *options ? options : "{}");
        m->threshold = j.value("threshold", m->threshold);
    } catch (const std::exception &e) {
        std::snprintf(err, n, "options: %s", e.what());
        delete m;
        return nullptr;
    }
    return m;
}

int process(void *self, const esca_frame *f, esca_object *objs, uint32_t *nobjs, esca_lane *, uint32_t *nlanes)
{
    auto *m = static_cast<Motion *>(self);
    *nlanes = 0;
    if (!f->data) {
        *nobjs = 0;
        return 1;
    }
    std::vector<double> cell(size_t(m->gw * m->gh), 0);
    const uint32_t cw = f->width / m->gw, ch = f->height / m->gh;
    for (int gy = 0; gy < m->gh; ++gy)
        for (int gx = 0; gx < m->gw; ++gx) {
            double s = 0;
            int k = 0;
            for (uint32_t y = gy * ch; y < (gy + 1) * ch; y += 4)
                for (uint32_t x = gx * cw; x < (gx + 1) * cw; x += 4, ++k)
                    s += f->data[size_t(y) * f->stride + x];
            cell[size_t(gy * m->gw + gx)] = k ? s / k : 0;
        }
    uint32_t out = 0;
    if (m->prev.size() == cell.size()) {
        // One box around the moving cells of each row band (cheap, enough
        // for counts and zones).
        int x0 = m->gw, x1 = -1, y0 = m->gh, y1 = -1;
        for (int gy = 0; gy < m->gh; ++gy)
            for (int gx = 0; gx < m->gw; ++gx)
                if (std::fabs(cell[size_t(gy * m->gw + gx)] - m->prev[size_t(gy * m->gw + gx)]) > m->threshold) {
                    x0 = std::min(x0, gx), x1 = std::max(x1, gx), y0 = std::min(y0, gy), y1 = std::max(y1, gy);
                }
        if (x1 >= 0 && *nobjs > 0) {
            esca_object &o = objs[out++];
            std::strcpy(o.cls, "motion");
            o.score = 1.0f;
            o.x = float(x0) / m->gw;
            o.y = float(y0) / m->gh;
            o.w = float(x1 - x0 + 1) / m->gw;
            o.h = float(y1 - y0 + 1) / m->gh;
        }
    }
    m->prev = cell;
    *nobjs = out;
    return 0;
}

void destroy(void *self) { delete static_cast<Motion *>(self); }

const esca_vision_plugin kPlugin { ESCA_VISION_PLUGIN_ABI, "motion", "general", "1.0", create, process, destroy };
} // namespace

extern "C" const esca_vision_plugin *esca_vision_plugin_v1(void) { return &kPlugin; }
