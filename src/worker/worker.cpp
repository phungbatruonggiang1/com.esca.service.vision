// esca-vision-worker: one pipeline's plugin in a process of its own (SDD-32
// QA03). esca-visiond starts it with
//   fd 3  the camera stream socket (Camera1.OpenStream)
//   fd 4  results out: one JSON line per processed frame
//   fd 5  control in: "fps <n>\n" (0 pauses)
//   argv  <plugin.so> <options json>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <poll.h>
#include <string>
#include <sys/mman.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "esca/vision/plugin.h"
#include <esca/camera/stream.hpp>

using nlohmann::json;
using Clock = std::chrono::steady_clock;

int main(int argc, char **argv)
{
    if (argc < 3) {
        std::fprintf(stderr, "usage: esca-vision-worker <plugin.so> <options>\n");
        return 2;
    }
    void *lib = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
    if (!lib) {
        std::fprintf(stderr, "esca-vision-worker: %s\n", dlerror());
        return 3;
    }
    auto entry = reinterpret_cast<esca_vision_plugin_entry>(dlsym(lib, "esca_vision_plugin_v1"));
    const esca_vision_plugin *p = entry ? entry() : nullptr;
    if (!p || p->abi != ESCA_VISION_PLUGIN_ABI) {
        std::fprintf(stderr, "esca-vision-worker: %s is not a version 1 vision plugin\n", argv[1]);
        return 3;
    }
    char err[256] = {};
    void *self = p->create(argv[2], err, sizeof err);
    if (!self) {
        std::fprintf(stderr, "esca-vision-worker: %s: %s\n", p->name, err);
        return 4;
    }
    fcntl(5, F_SETFL, O_NONBLOCK);
    double fps = 1000;
    Clock::time_point last {};
    std::string ctl;
    esca_object objs[ESCA_VISION_MAX_OBJECTS];
    esca_lane lanes[ESCA_VISION_MAX_LANES];
    for (;;) {
        char buf[64];
        ssize_t n;
        while ((n = ::read(5, buf, sizeof buf)) > 0) {
            ctl.append(buf, static_cast<std::size_t>(n));
            std::size_t nl;
            while ((nl = ctl.find('\n')) != std::string::npos) {
                const std::string line = ctl.substr(0, nl);
                ctl.erase(0, nl + 1);
                if (line.rfind("fps ", 0) == 0)
                    fps = std::stod(line.substr(4));
            }
        }
        if (n == 0)
            break; // the service went away
        esca::camera::FrameHeader h;
        int fd = -1;
        pollfd pf { 3, POLLIN, 0 };
        if (::poll(&pf, 1, 500) <= 0)
            continue;
        if (!esca::camera::recvFrame(3, h, fd))
            break; // the stream ended
        const auto now = Clock::now();
        const bool due = fps > 0 && (fps >= 1000 || now - last >= std::chrono::duration<double>(1.0 / fps));
        if (due) {
            last = now;
            const void *map = fd >= 0 ? mmap(nullptr, h.bytes, PROT_READ, MAP_SHARED, fd, 0) : MAP_FAILED;
            esca_frame f { h.seq, h.tsNs, h.width, h.height, h.stride, h.offsetUv, h.fourcc, h.bytes, fd,
                           map == MAP_FAILED ? nullptr : static_cast<const uint8_t *>(map) };
            uint32_t no = ESCA_VISION_MAX_OBJECTS, nl = ESCA_VISION_MAX_LANES;
            const auto t0 = Clock::now();
            const int rc = p->process(self, &f, objs, &no, lanes, &nl);
            const double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
            if (map != MAP_FAILED)
                munmap(const_cast<void *>(map), h.bytes);
            json out { { "seq", h.seq }, { "ts", h.tsNs }, { "ms", ms }, { "rc", rc } };
            json o = json::array(), l = json::array();
            for (uint32_t i = 0; rc == 0 && i < no; ++i)
                o.push_back({ objs[i].cls, objs[i].score, objs[i].x, objs[i].y, objs[i].w, objs[i].h });
            for (uint32_t i = 0; rc == 0 && i < nl; ++i) {
                json pts = json::array();
                for (uint32_t k = 0; k < lanes[i].n && k < ESCA_VISION_MAX_LANE_POINTS; ++k)
                    pts.push_back({ lanes[i].pts[k][0], lanes[i].pts[k][1] });
                l.push_back({ { "id", lanes[i].id }, { "pts", pts } });
            }
            out["objects"] = o;
            out["lanes"] = l;
            const std::string line = out.dump() + "\n";
            if (::write(4, line.data(), line.size()) < 0)
                break;
        }
        if (fd >= 0)
            ::close(fd);
        esca::camera::sendRelease(3, h.slot);
    }
    p->destroy(self);
    return 0;
}
