// Vision pipelines (SDD-32): per source and kind, a plugin running in its own
// esca-vision-worker process on frames from Camera1.OpenStream, and here the
// tracking, ADAS warnings, zones and lines, rates by level and the D-Bus face.

#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <sdbus-c++/sdbus-c++.h>

#include "adas.hpp"

namespace esca::vision {

struct PluginInfo {
    std::string name, kind, version, path;
};
/// Plugins in `dirs` (*.so exporting esca_vision_plugin_v1).
std::vector<PluginInfo> scanPlugins(const std::vector<std::string> &dirs);

class Pipelines {
public:
    struct Config {
        std::vector<std::string> pluginDirs { "/usr/lib/esca/vision/plugins", "/var/lib/esca/plugins" };
        std::string worker = "/usr/libexec/esca/esca-vision-worker";
        double resultsHz = 10;
        double fps = 30;
        AdasParams adas;
    };

    Pipelines(sdbus::IConnection &bus, sdbus::IObject &object, const sdbus::InterfaceName &iface, Config cfg);
    ~Pipelines();

    struct Pipeline;

private:
    void registerApi();
    std::string create(const std::string &owner, const std::string &source, const std::string &kind, const std::string &plugin,
                       const std::map<std::string, sdbus::Variant> &opts);
    void destroy(const std::string &id);
    void spawn(Pipeline &p);
    void reader(Pipeline *p);
    void setRates();

    sdbus::IConnection &bus_;
    sdbus::IObject &object_;
    sdbus::InterfaceName iface_;
    Config cfg_;
    std::unique_ptr<sdbus::IProxy> camera_, vehicle_, guard_, busDaemon_;
    mutable std::mutex m_;
    std::map<std::string, std::unique_ptr<Pipeline>> pipelines_;
    VehicleState vehicle_state_;
    std::atomic<int> level_ { 0 };
    std::atomic<bool> quit_ { false };
    unsigned next_ = 1;
    std::mutex janitorsMutex_;
    std::vector<std::thread> janitors_;
};

} // namespace esca::vision
