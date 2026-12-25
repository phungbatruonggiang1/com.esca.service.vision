#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <string>

#include <sdbus-c++/sdbus-c++.h>

#include "esca/vision/client.hpp" // kServiceName
#include "pipelines.hpp"
#ifdef ESCA_VISION_TFLITE
#include "service.hpp"
#endif

namespace {

sdbus::IConnection *g_connection = nullptr;

void handle_signal(int)
{
    // Leaving the event loop unwinds the service, which stops the worker and
    // releases our handle on the camera. Dying with it held would keep the
    // camera service streaming for a client that no longer exists.
    if (g_connection)
        g_connection->leaveEventLoop();
}

int usage()
{
    std::fprintf(stderr,
                 "usage: esca-visiond [options]\n"
                 "  --model PATH      .tflite detector\n"
                 "  --labels PATH     label list, one per line\n"
                 "  --threshold F     minimum score, default 0.5\n"
                 "  --every N         run the model on every Nth frame (default 3)\n"
                 "  --threads N       interpreter threads (default 3 of 4 cores)\n"
                 "  --no-xnnpack      disable the XNNPACK delegate\n"
                 "  --autostart       detect from startup instead of waiting for Start()\n");
    return 2;
}

} // namespace

int main(int argc, char **argv)
{
    using namespace esca::vision;

#ifdef ESCA_VISION_TFLITE
    VisionService::Config config;
#endif
    Pipelines::Config pipes;
    bool session = false;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto next = [&]() -> std::string { return i + 1 < argc ? argv[++i] : ""; };

        if (arg == "--session") { session = true; continue; }
        if (arg == "--plugins") { pipes.pluginDirs = { next() }; continue; }
        if (arg == "--worker") { pipes.worker = next(); continue; }
#ifdef ESCA_VISION_TFLITE
        if (arg == "--model") config.detector.model = next();
        else if (arg == "--labels") config.detector.labels = next();
        else if (arg == "--threshold") config.detector.threshold = std::stof(next());
        else if (arg == "--threads") config.detector.threads = std::stoi(next());
        else if (arg == "--no-xnnpack") config.detector.xnnpack = false;
        else if (arg == "--every") config.every = static_cast<uint32_t>(std::stoul(next()));
        else if (arg == "--autostart") config.autostart = true;
        else return usage();
#else
        return usage();
#endif
    }

    try {
        auto connection = session ? sdbus::createSessionBusConnection(sdbus::ServiceName{ kServiceName })
                                  : sdbus::createSystemBusConnection(sdbus::ServiceName{ kServiceName });
        g_connection = connection.get();

        std::signal(SIGINT, handle_signal);
        std::signal(SIGTERM, handle_signal);

#ifdef ESCA_VISION_TFLITE
        // The detector of the Pi 4 (Start, Detections) on the camera ring.
        VisionService service(*connection, config);
        std::string error;
        if (!service.load(error))
            std::fprintf(stderr, "esca-visiond: detector unavailable: %s\n", error.c_str());
        else
            service.autostart();
        sdbus::IObject &object = service.object();
#else
        auto owned = sdbus::createObject(*connection, sdbus::ObjectPath{ kObjectPath });
        sdbus::IObject &object = *owned;
#endif
        // Pipelines on DX sources (SDD-32), in the same interface.
        Pipelines pipelines(*connection, object, sdbus::InterfaceName{ kInterface }, pipes);

        std::fprintf(stderr, "esca-visiond: ready on %s\n", kServiceName);
        connection->enterEventLoop();
        std::fprintf(stderr, "esca-visiond: shutting down\n");
        return 0;
    } catch (const std::exception &e) {
        std::fprintf(stderr, "esca-visiond: fatal: %s\n", e.what());
        return 1;
    }
}
