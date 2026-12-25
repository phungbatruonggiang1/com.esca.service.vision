// "replay": detections and lanes from a JSON file, one entry per processed
// frame and repeating — for testing a pipeline end to end without a model.
//   {"file": "/path/script.json"}  with  [{"objects": [["car", 0.9, x, y, w, h]], "lanes": [...]}, ...]
// {"crash_after": N} aborts after N frames (to test isolation).

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>

#include <nlohmann/json.hpp>

#include "esca/vision/plugin.h"

namespace {
struct Replay {
    nlohmann::json frames;
    size_t at = 0, crashAfter = 0, seen = 0;
};

void *create(const char *options, char *err, size_t n)
{
    try {
        const auto o = nlohmann::json::parse(options && *options ? options : "{}");
        auto *r = new Replay;
        std::ifstream in(o.at("file").get<std::string>());
        if (!in)
            throw std::runtime_error("cannot read the script");
        r->frames = nlohmann::json::parse(in);
        r->crashAfter = o.value("crash_after", 0u);
        return r;
    } catch (const std::exception &e) {
        std::snprintf(err, n, "%s", e.what());
        return nullptr;
    }
}

int process(void *self, const esca_frame *, esca_object *objs, uint32_t *nobjs, esca_lane *lanes, uint32_t *nlanes)
{
    auto *r = static_cast<Replay *>(self);
    if (r->crashAfter && ++r->seen > r->crashAfter)
        std::abort();
    const auto &f = r->frames.at(r->at++ % r->frames.size());
    uint32_t no = 0, nl = 0;
    for (const auto &o : f.value("objects", nlohmann::json::array())) {
        if (no >= *nobjs)
            break;
        esca_object &x = objs[no++];
        std::snprintf(x.cls, sizeof x.cls, "%s", o[0].get<std::string>().c_str());
        x.score = o[1].get<float>();
        x.x = o[2].get<float>();
        x.y = o[3].get<float>();
        x.w = o[4].get<float>();
        x.h = o[5].get<float>();
    }
    for (const auto &l : f.value("lanes", nlohmann::json::array())) {
        if (nl >= *nlanes)
            break;
        esca_lane &x = lanes[nl++];
        x.id = l.value("id", nl);
        x.n = 0;
        for (const auto &p : l.at("pts"))
            if (x.n < ESCA_VISION_MAX_LANE_POINTS) {
                x.pts[x.n][0] = p[0].get<float>();
                x.pts[x.n][1] = p[1].get<float>();
                ++x.n;
            }
    }
    *nobjs = no;
    *nlanes = nl;
    return 0;
}

void destroy(void *self) { delete static_cast<Replay *>(self); }

const esca_vision_plugin kPlugin { ESCA_VISION_PLUGIN_ABI, "replay", "any", "1.0", create, process, destroy };
} // namespace

extern "C" const esca_vision_plugin *esca_vision_plugin_v1(void) { return &kPlugin; }
