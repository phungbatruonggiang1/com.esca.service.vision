#include "pipelines.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <dlfcn.h>
#include <fcntl.h>
#include <filesystem>
#include <poll.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

#include <nlohmann/json.hpp>

#include "esca/vision/plugin.h"

namespace fs = std::filesystem;
using nlohmann::json;
using Clock = std::chrono::steady_clock;

namespace esca::vision {

std::vector<PluginInfo> scanPlugins(const std::vector<std::string> &dirs)
{
    std::map<std::string, PluginInfo> byName;
    for (const auto &d : dirs) {
        std::error_code ec;
        for (const auto &e : fs::directory_iterator(d, ec)) {
            if (e.path().extension() != ".so")
                continue;
            void *lib = dlopen(e.path().c_str(), RTLD_LAZY | RTLD_LOCAL);
            if (!lib)
                continue;
            if (auto entry = reinterpret_cast<esca_vision_plugin_entry>(dlsym(lib, "esca_vision_plugin_v1")))
                if (const esca_vision_plugin *p = entry(); p && p->abi == ESCA_VISION_PLUGIN_ABI)
                    byName[p->name] = { p->name, p->kind, p->version, e.path().string() };
            dlclose(lib);
        }
    }
    std::vector<PluginInfo> out;
    for (auto &[n, p] : byName)
        out.push_back(p);
    return out;
}

struct Pipelines::Pipeline {
    std::string id, source, kind, options;
    PluginInfo plugin;
    std::set<std::string> owners;
    pid_t pid = -1;
    int results = -1, control = -1;
    std::thread thread;
    std::atomic<bool> alive { true };
    Tracker tracker;
    Adas adas;
    Geometry geometry;
    std::mutex m; // geometry setup, stats
    // Stats over the last results.
    std::vector<double> ms;
    std::vector<Clock::time_point> stamps;
    uint64_t restarts = 0, dropped = 0;
    Clock::time_point lastResults {};
    double fps = 30;
};

Pipelines::Pipelines(sdbus::IConnection &bus, sdbus::IObject &object, const sdbus::InterfaceName &iface, Config cfg)
    : bus_(bus), object_(object), iface_(iface), cfg_(std::move(cfg))
{
    std::signal(SIGPIPE, SIG_IGN);
    camera_ = sdbus::createProxy(bus_, sdbus::ServiceName { "vn.sparc.esca.Camera1" }, sdbus::ObjectPath { "/vn/sparc/esca/Camera1" });
    vehicle_ = sdbus::createProxy(bus_, sdbus::ServiceName { "vn.sparc.esca.Vehicle1" }, sdbus::ObjectPath { "/vn/sparc/esca/Vehicle1" });
    guard_ = sdbus::createProxy(bus_, sdbus::ServiceName { "vn.sparc.esca.Guard1" }, sdbus::ObjectPath { "/vn/sparc/esca/Guard1" });
    busDaemon_ = sdbus::createProxy(bus_, sdbus::ServiceName { "org.freedesktop.DBus" }, sdbus::ObjectPath { "/org/freedesktop/DBus" });

    // Speed and indicators gate the ADAS warnings (FR04).
    vehicle_->uponSignal("Changed").onInterface("vn.sparc.esca.Vehicle1")
        .call([this](const std::string &name, const sdbus::Variant &v, uint64_t) {
            std::lock_guard<std::mutex> l(m_);
            const double x = v.get<double>();
            if (name == "speed_kmh") {
                vehicle_state_.speedKmh = x;
                vehicle_state_.speedKnown = true;
            } else if (name == "indicator_left") {
                vehicle_state_.indicatorLeft = x != 0;
            } else if (name == "indicator_right") {
                vehicle_state_.indicatorRight = x != 0;
            }
        });
    vehicle_->callMethodAsync("Subscribe").onInterface("vn.sparc.esca.Vehicle1")
        .withArguments(std::vector<std::string> { "speed_kmh", "indicator_left", "indicator_right" })
        .uponReplyInvoke([](std::optional<sdbus::Error>) {});
    vehicle_->uponSignal("StaleChanged").onInterface("vn.sparc.esca.Vehicle1").call([this](const std::string &name, bool stale) {
        if (name == "speed_kmh" && stale) {
            std::lock_guard<std::mutex> l(m_);
            vehicle_state_.speedKnown = false; // an unknown speed raises nothing
        }
    });
    // Rates by level (FR06).
    guard_->uponSignal("LevelChanged").onInterface("vn.sparc.esca.Guard1")
        .call([this](uint32_t level, uint32_t, const std::vector<std::string> &) {
            level_ = static_cast<int>(level);
            setRates();
        });
    guard_->callMethodAsync("GetLevel").onInterface("vn.sparc.esca.Guard1")
        .uponReplyInvoke([this](std::optional<sdbus::Error> e, uint32_t level, std::vector<std::string>) {
            if (!e) {
                level_ = static_cast<int>(level);
                setRates();
            }
        });
    // The last client leaving destroys a pipeline (FR01).
    busDaemon_->uponSignal("NameOwnerChanged").onInterface("org.freedesktop.DBus")
        .call([this](const std::string &name, const std::string &, const std::string &owner) {
            if (!owner.empty())
                return;
            std::vector<std::string> gone;
            {
                std::lock_guard<std::mutex> l(m_);
                for (auto &[id, p] : pipelines_)
                    if (p->owners.erase(name) && p->owners.empty())
                        gone.push_back(id);
            }
            for (const auto &id : gone)
                destroy(id);
        });
    registerApi();
}

Pipelines::~Pipelines()
{
    quit_ = true;
    std::vector<std::string> ids;
    {
        std::lock_guard<std::mutex> l(m_);
        for (auto &[id, p] : pipelines_)
            ids.push_back(id);
    }
    for (const auto &id : ids)
        destroy(id);
    std::lock_guard<std::mutex> l(janitorsMutex_);
    for (auto &t : janitors_)
        t.join();
}

void Pipelines::spawn(Pipeline &p)
{
    sdbus::UnixFd stream;
    sdbus::Struct<uint32_t, uint32_t, uint32_t, uint32_t> fmt;
    camera_->callMethod("OpenStream").onInterface("vn.sparc.esca.Camera1").withTimeout(std::chrono::seconds(5))
        .withArguments(p.source).storeResultsTo(stream, fmt);
    p.fps = std::get<3>(fmt) ? std::get<3>(fmt) : cfg_.fps;
    int res[2], ctl[2];
    if (pipe2(res, O_CLOEXEC) < 0 || pipe2(ctl, O_CLOEXEC) < 0)
        throw std::runtime_error("pipe");
    const int sfd = stream.release();
    const pid_t pid = fork();
    if (pid == 0) {
        // Only async-signal-safe calls until exec.
        dup2(sfd, 3);
        dup2(res[1], 4);
        dup2(ctl[0], 5);
        for (int fd = 6; fd < 1024; ++fd)
            ::close(fd);
        execl(cfg_.worker.c_str(), "esca-vision-worker", p.plugin.path.c_str(), p.options.c_str(), static_cast<char *>(nullptr));
        _exit(127);
    }
    ::close(sfd);
    ::close(res[1]);
    ::close(ctl[0]);
    if (pid < 0)
        throw std::runtime_error("cannot start the worker");
    p.pid = pid;
    p.results = res[0];
    p.control = ctl[1];
    const std::string rate = "fps " + std::to_string(allowedFps(p.kind, level_, p.fps)) + "\n";
    (void)!::write(p.control, rate.data(), rate.size());
}

void Pipelines::setRates()
{
    std::lock_guard<std::mutex> l(m_);
    for (auto &[id, p] : pipelines_)
        if (p->control >= 0) {
            const std::string rate = "fps " + std::to_string(allowedFps(p->kind, level_, p->fps)) + "\n";
            (void)!::write(p->control, rate.data(), rate.size());
        }
}

void Pipelines::reader(Pipeline *p)
{
    std::string buf;
    while (p->alive && !quit_) {
        pollfd pf { p->results, POLLIN, 0 };
        if (::poll(&pf, 1, 500) <= 0)
            continue;
        char tmp[65536];
        const ssize_t n = ::read(p->results, tmp, sizeof tmp);
        if (n <= 0) {
            // The worker died (a plugin crash): this pipeline restarts, the
            // others never noticed (QA03).
            int status = 0;
            waitpid(p->pid, &status, 0);
            ::close(p->results);
            ::close(p->control);
            p->results = p->control = -1;
            if (!p->alive || quit_)
                return;
            ++p->restarts;
            std::fprintf(stderr, "esca-visiond: pipeline %s: worker ended (%d); restarting\n", p->id.c_str(), status);
            object_.emitSignal("Event").onInterface(iface_).withArguments(p->id, std::string("restart"),
                std::map<std::string, sdbus::Variant> { { "status", sdbus::Variant(static_cast<int32_t>(status)) } });
            std::this_thread::sleep_for(std::chrono::seconds(1));
            if (!p->alive || quit_)
                return; // destroyed while waiting: no new worker
            try {
                // Not under m_: spawn waits for esca-camerad on the bus.
                spawn(*p);
            } catch (const std::exception &e) {
                std::fprintf(stderr, "esca-visiond: pipeline %s: %s\n", p->id.c_str(), e.what());
                std::this_thread::sleep_for(std::chrono::seconds(2));
            }
            continue;
        }
        buf.append(tmp, static_cast<std::size_t>(n));
        std::size_t nl;
        while ((nl = buf.find('\n')) != std::string::npos) {
            json r;
            try {
                r = json::parse(buf.substr(0, nl));
            } catch (const json::exception &) {
                buf.erase(0, nl + 1);
                continue;
            }
            buf.erase(0, nl + 1);
            const uint64_t seq = r.value("seq", 0ull), ts = r.value("ts", 0ull);
            std::vector<Sighting> dets;
            for (const auto &o : r.value("objects", json::array()))
                dets.push_back({ o[0].get<std::string>(), o[1].get<double>(), { o[2].get<double>(), o[3].get<double>(), o[4].get<double>(), o[5].get<double>() } });
            std::vector<Lane> lanes;
            for (const auto &l : r.value("lanes", json::array())) {
                Lane ln;
                ln.id = l.value("id", 0u);
                for (const auto &pt : l.at("pts"))
                    ln.points.emplace_back(pt[0].get<double>(), pt[1].get<double>());
                lanes.push_back(ln);
            }
            // Tracking and warnings use the monotonic time of arrival: the
            // camera's timestamps are the pipeline's, not the vehicle's.
            const uint64_t now = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count());
            const auto &tracks = p->tracker.update(dets, now);
            VehicleState v;
            {
                std::lock_guard<std::mutex> l(m_);
                v = vehicle_state_;
            }
            std::vector<Warning> warnings;
            std::vector<Event> events;
            {
                std::lock_guard<std::mutex> l(p->m);
                if (p->kind == "adas")
                    warnings = p->adas.evaluate(tracks, lanes, v, now);
                else
                    events = p->geometry.update(tracks);
                p->ms.push_back(r.value("ms", 0.0));
                p->stamps.push_back(Clock::now());
                if (p->ms.size() > 100) {
                    p->ms.erase(p->ms.begin());
                    p->stamps.erase(p->stamps.begin());
                }
            }
            for (const auto &w : warnings)
                object_.emitSignal("Warning").onInterface(iface_).withArguments(p->id, w.type, w.ttc, w.track);
            for (const auto &e : events)
                object_.emitSignal("Event").onInterface(iface_).withArguments(p->id, e.type,
                    std::map<std::string, sdbus::Variant> { { "name", sdbus::Variant(e.name) }, { "track", sdbus::Variant(e.track) },
                                                           { "class", sdbus::Variant(e.cls) }, { "direction", sdbus::Variant(static_cast<int32_t>(e.direction)) } });
            // Results at most resultsHz (FR03), always tied to their frame.
            const auto t = Clock::now();
            if (t - p->lastResults >= std::chrono::duration<double>(1.0 / cfg_.resultsHz)) {
                p->lastResults = t;
                std::vector<sdbus::Struct<uint32_t, std::string, double, double, double, double, double>> objs;
                for (const auto &tr : tracks)
                    if (tr.misses == 0)
                        objs.emplace_back(tr.id, tr.cls, tr.score, tr.box.x, tr.box.y, tr.box.w, tr.box.h);
                std::vector<sdbus::Struct<uint32_t, std::vector<sdbus::Struct<double, double>>>> lns;
                for (const auto &l : lanes) {
                    std::vector<sdbus::Struct<double, double>> pts;
                    for (const auto &[x, y] : l.points)
                        pts.emplace_back(x, y);
                    lns.emplace_back(l.id, pts);
                }
                object_.emitSignal("Results").onInterface(iface_).withArguments(p->id, seq, ts, objs, lns);
            }
        }
    }
}

std::string Pipelines::create(const std::string &owner, const std::string &source, const std::string &kind, const std::string &plugin,
                              const std::map<std::string, sdbus::Variant> &opts)
{
    if (kind != "adas" && kind != "general")
        throw std::invalid_argument("kind is adas or general");
    const auto plugins = scanPlugins(cfg_.pluginDirs);
    const auto it = std::find_if(plugins.begin(), plugins.end(), [&](const PluginInfo &p) { return p.name == plugin; });
    if (it == plugins.end())
        throw std::invalid_argument("no plugin " + plugin);
    if (it->kind != "any" && it->kind != kind)
        throw std::invalid_argument("plugin " + plugin + " is for " + it->kind);
    json o = json::object();
    for (const auto &[k, v] : opts) {
        const std::string t = v.peekValueType();
        if (t == "s") o[k] = v.get<std::string>();
        else if (t == "d") o[k] = v.get<double>();
        else if (t == "u") o[k] = v.get<uint32_t>();
        else if (t == "i") o[k] = v.get<int32_t>();
        else if (t == "b") o[k] = v.get<bool>();
    }
    std::lock_guard<std::mutex> l(m_);
    // The same source, kind and plugin is shared by its clients.
    for (auto &[id, p] : pipelines_)
        if (p->source == source && p->kind == kind && p->plugin.name == plugin && p->options == o.dump()) {
            p->owners.insert(owner);
            return id;
        }
    auto p = std::make_unique<Pipeline>();
    p->id = "p" + std::to_string(next_++);
    p->source = source;
    p->kind = kind;
    p->plugin = *it;
    p->options = o.dump();
    p->owners.insert(owner);
    p->adas = Adas(cfg_.adas);
    spawn(*p);
    Pipeline *raw = p.get();
    raw->thread = std::thread([this, raw] { reader(raw); });
    const std::string id = p->id;
    pipelines_[id] = std::move(p);
    std::fprintf(stderr, "esca-visiond: pipeline %s: %s %s on %s\n", id.c_str(), kind.c_str(), plugin.c_str(), source.c_str());
    return id;
}

void Pipelines::destroy(const std::string &id)
{
    std::unique_ptr<Pipeline> p;
    {
        std::lock_guard<std::mutex> l(m_);
        const auto it = pipelines_.find(id);
        if (it == pipelines_.end())
            return;
        p = std::move(it->second);
        pipelines_.erase(it);
    }
    p->alive = false;
    if (p->pid > 0)
        ::kill(p->pid, SIGTERM);
    std::fprintf(stderr, "esca-visiond: pipeline %s: destroyed\n", id.c_str());
    // Joined elsewhere: this may run on the bus thread, and the reader may be
    // waiting to emit a signal on the same connection.
    std::lock_guard<std::mutex> l(janitorsMutex_);
    janitors_.emplace_back([p = std::move(p)]() mutable {
        if (p->thread.joinable())
            p->thread.join();
        // The reader may have started a worker before it saw alive go false.
        if (p->results >= 0) {
            ::kill(p->pid, SIGTERM);
            waitpid(p->pid, nullptr, 0);
            ::close(p->results);
            ::close(p->control);
        }
    });
}

void Pipelines::registerApi()
{
    auto sender = [this] { return std::string(object_.getCurrentlyProcessedMessage().getSender()); };
    auto bad = [](const char *name, const std::string &what) { return sdbus::Error(sdbus::Error::Name { name }, what); };
    using Pts = std::vector<sdbus::Struct<double, double>>;
    auto shapes = [](const std::vector<sdbus::Struct<std::string, Pts>> &in) {
        std::vector<Zone> out;
        for (const auto &z : in) {
            Zone x;
            x.name = std::get<0>(z);
            for (const auto &pt : std::get<1>(z))
                x.points.emplace_back(std::get<0>(pt), std::get<1>(pt));
            out.push_back(x);
        }
        return out;
    };
    object_.addVTable(
        sdbus::registerMethod("ListPlugins").implementedAs([this] {
            std::vector<sdbus::Struct<std::string, std::string, std::string>> out;
            for (const auto &p : scanPlugins(cfg_.pluginDirs))
                out.emplace_back(p.name, p.kind, p.version);
            return out;
        }),
        sdbus::registerMethod("CreatePipeline").implementedAs([this, sender, bad](const std::string &source, const std::string &kind,
                                                                                  const std::string &plugin,
                                                                                  const std::map<std::string, sdbus::Variant> &opts) {
            try {
                return create(sender(), source, kind, plugin, opts);
            } catch (const std::invalid_argument &e) {
                throw bad("vn.sparc.esca.Error.InvalidArgument", e.what());
            } catch (const sdbus::Error &e) {
                throw bad("vn.sparc.esca.Error.Unavailable", "camera: " + e.getMessage());
            } catch (const std::exception &e) {
                throw bad("vn.sparc.esca.Error.Unavailable", e.what());
            }
        }),
        sdbus::registerMethod("DestroyPipeline").implementedAs([this, sender, bad](const std::string &id) {
            bool last = false;
            {
                std::lock_guard<std::mutex> l(m_);
                const auto it = pipelines_.find(id);
                if (it == pipelines_.end())
                    throw bad("vn.sparc.esca.Error.NotFound", "no pipeline " + id);
                it->second->owners.erase(sender());
                last = it->second->owners.empty();
            }
            if (last)
                destroy(id);
        }),
        sdbus::registerMethod("SetZones").implementedAs([this, shapes, bad](const std::string &id, const std::vector<sdbus::Struct<std::string, Pts>> &z) {
            std::lock_guard<std::mutex> l(m_);
            const auto it = pipelines_.find(id);
            if (it == pipelines_.end())
                throw bad("vn.sparc.esca.Error.NotFound", "no pipeline " + id);
            std::lock_guard<std::mutex> pl(it->second->m);
            it->second->geometry.setZones(shapes(z));
        }),
        sdbus::registerMethod("SetLines").implementedAs([this, shapes, bad](const std::string &id, const std::vector<sdbus::Struct<std::string, Pts>> &z) {
            std::lock_guard<std::mutex> l(m_);
            const auto it = pipelines_.find(id);
            if (it == pipelines_.end())
                throw bad("vn.sparc.esca.Error.NotFound", "no pipeline " + id);
            std::lock_guard<std::mutex> pl(it->second->m);
            it->second->geometry.setLines(shapes(z));
        }),
        sdbus::registerMethod("GetStats").implementedAs([this, bad](const std::string &id) {
            std::lock_guard<std::mutex> l(m_);
            const auto it = pipelines_.find(id);
            if (it == pipelines_.end())
                throw bad("vn.sparc.esca.Error.NotFound", "no pipeline " + id);
            Pipeline &p = *it->second;
            std::lock_guard<std::mutex> pl(p.m);
            std::vector<double> ms = p.ms;
            std::sort(ms.begin(), ms.end());
            auto pct = [&](double q) { return ms.empty() ? 0.0 : ms[std::min(ms.size() - 1, std::size_t(q * ms.size()))]; };
            double fps = 0;
            if (p.stamps.size() >= 2)
                fps = (p.stamps.size() - 1) / std::chrono::duration<double>(p.stamps.back() - p.stamps.front()).count();
            json counts = p.geometry.counts();
            return std::map<std::string, sdbus::Variant> {
                { "fps", sdbus::Variant(fps) },
                { "latency_p50_ms", sdbus::Variant(pct(0.5)) },
                { "latency_p95_ms", sdbus::Variant(pct(0.95)) },
                { "dropped", sdbus::Variant(p.dropped) },
                { "restarts", sdbus::Variant(p.restarts) },
                { "allowed_fps", sdbus::Variant(allowedFps(p.kind, level_, p.fps)) },
                { "counts", sdbus::Variant(counts.dump()) },
                { "plugin", sdbus::Variant(p.plugin.name) },
            };
        }),
        sdbus::registerSignal("Results")
            .withParameters<std::string, uint64_t, uint64_t, std::vector<sdbus::Struct<uint32_t, std::string, double, double, double, double, double>>,
                            std::vector<sdbus::Struct<uint32_t, std::vector<sdbus::Struct<double, double>>>>>(),
        sdbus::registerSignal("Warning").withParameters<std::string, std::string, double, uint32_t>(),
        sdbus::registerSignal("Event").withParameters<std::string, std::string, std::map<std::string, sdbus::Variant>>())
        .forInterface(iface_);
}

} // namespace esca::vision
