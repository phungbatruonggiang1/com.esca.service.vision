// What a vision pipeline makes of a plugin's detections (SDD-32): tracks,
// time to collision, the ADAS warnings with their gates and hysteresis,
// zones and lines with counts, and the rate each level allows.
//
// Coordinates are normalised to the frame (0..1, origin top left).

#pragma once

#include <chrono>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace esca::vision {

struct Box {
    double x = 0, y = 0, w = 0, h = 0;
    double cx() const { return x + w / 2; }
    double bottom() const { return y + h; }
    double area() const { return w * h; }
};
double iou(const Box &a, const Box &b);

struct Sighting {
    std::string cls;
    double score = 0;
    Box box;
};

struct Track {
    uint32_t id = 0;
    std::string cls;
    double score = 0;
    Box box;
    uint64_t lastTsNs = 0;
    unsigned hits = 0, misses = 0;
    // For time to collision: box height (a proxy of distance) over time.
    double prevHeight = 0;
    uint64_t prevTsNs = 0;
    std::optional<double> ttc; ///< seconds, smoothed; nothing when not approaching
};

/// Greedy IoU association; a track lives `maxMisses` frames without a match.
class Tracker {
public:
    explicit Tracker(double minIou = 0.3, unsigned maxMisses = 5) : minIou_(minIou), maxMisses_(maxMisses) {}
    const std::vector<Track> &update(const std::vector<Sighting> &d, uint64_t tsNs);
    const std::vector<Track> &tracks() const { return tracks_; }

private:
    double minIou_;
    unsigned maxMisses_;
    uint32_t next_ = 1;
    std::vector<Track> tracks_;
};

struct Lane {
    uint32_t id = 0;
    std::vector<std::pair<double, double>> points; ///< from near (bottom) to far
};

struct Warning {
    std::string type; ///< fcw, pedestrian, ldw-left, ldw-right
    double ttc = 0;
    uint32_t track = 0;
};

struct VehicleState {
    double speedKmh = 0;
    bool speedKnown = false;
    bool indicatorLeft = false, indicatorRight = false;
};

struct AdasParams {
    double fcwTtcS = 2.5, pedestrianTtcS = 3.0;
    double minSpeedKmh = 30;    ///< FR04: suppressed below
    double corridor = 0.25;     ///< half width of the ego path at the bottom of the frame
    double ldwMargin = 0.08;    ///< how close to a lane line counts as crossing
    std::chrono::milliseconds repeat { 2000 }; ///< QA04: one warning per 2 s per track
    std::set<std::string> vehicles { "car", "truck", "bus", "motorcycle", "vehicle" };
};

class Adas {
public:
    explicit Adas(AdasParams p = {}) : p_(std::move(p)) {}
    /// Warnings for this frame, after the gates and the hysteresis.
    std::vector<Warning> evaluate(const std::vector<Track> &tracks, const std::vector<Lane> &lanes, const VehicleState &v,
                                  uint64_t tsNs);

private:
    bool inCorridor(const Box &b) const;
    bool allow(const std::string &key, uint64_t tsNs);
    AdasParams p_;
    std::map<std::string, uint64_t> last_;
};

/// Zones (polygons) and lines (segments) for the general pipeline (FR05).
struct Zone {
    std::string name;
    std::vector<std::pair<double, double>> points;
};
struct Event {
    std::string type; ///< enter, leave, cross
    std::string name; ///< zone or line
    uint32_t track = 0;
    std::string cls;
    int direction = 0; ///< for cross: +1 left to right of the line's direction, −1 the other way
};

class Geometry {
public:
    void setZones(std::vector<Zone> z) { zones_ = std::move(z); }
    void setLines(std::vector<Zone> l) { lines_ = std::move(l); }
    std::vector<Event> update(const std::vector<Track> &tracks);
    /// Crossings per line per class.
    const std::map<std::string, std::map<std::string, unsigned>> &counts() const { return counts_; }

private:
    std::vector<Zone> zones_, lines_;
    std::map<uint32_t, std::pair<double, double>> lastPos_;
    std::map<std::pair<uint32_t, std::string>, bool> inside_;
    std::map<std::string, std::map<std::string, unsigned>> counts_;
};
bool insidePolygon(const std::vector<std::pair<double, double>> &poly, double x, double y);

/// Frames per second a pipeline may run at (FR06): 0 is paused.
double allowedFps(const std::string &kind, int level, double configured);

} // namespace esca::vision
