#include "adas.hpp"

#include <algorithm>
#include <cmath>

namespace esca::vision {

double iou(const Box &a, const Box &b)
{
    const double x1 = std::max(a.x, b.x), y1 = std::max(a.y, b.y);
    const double x2 = std::min(a.x + a.w, b.x + b.w), y2 = std::min(a.y + a.h, b.y + b.h);
    const double inter = std::max(0.0, x2 - x1) * std::max(0.0, y2 - y1);
    const double uni = a.area() + b.area() - inter;
    return uni > 0 ? inter / uni : 0;
}

const std::vector<Track> &Tracker::update(const std::vector<Sighting> &dets, uint64_t ts)
{
    std::vector<bool> used(dets.size(), false);
    // Best matches first.
    struct Pair {
        double iou;
        std::size_t t, d;
    };
    std::vector<Pair> pairs;
    for (std::size_t t = 0; t < tracks_.size(); ++t)
        for (std::size_t d = 0; d < dets.size(); ++d)
            if (dets[d].cls == tracks_[t].cls) {
                const double v = iou(tracks_[t].box, dets[d].box);
                if (v >= minIou_)
                    pairs.push_back({ v, t, d });
            }
    std::sort(pairs.begin(), pairs.end(), [](const Pair &a, const Pair &b) { return a.iou > b.iou; });
    std::vector<bool> matched(tracks_.size(), false);
    for (const auto &p : pairs) {
        if (matched[p.t] || used[p.d])
            continue;
        matched[p.t] = used[p.d] = true;
        Track &tr = tracks_[p.t];
        const Sighting &d = dets[p.d];
        // Time to collision from the growth of the box height: a box that
        // grows by a factor k in dt is reached in dt / (k - 1).
        if (tr.prevTsNs && ts > tr.prevTsNs && tr.prevHeight > 0) {
            const double dt = double(ts - tr.prevTsNs) / 1e9;
            const double k = d.box.h / tr.prevHeight;
            if (dt >= 0.05) {
                if (k > 1.001) {
                    const double t = dt / (k - 1);
                    tr.ttc = tr.ttc ? 0.6 * *tr.ttc + 0.4 * t : t;
                } else {
                    tr.ttc.reset();
                }
                tr.prevHeight = d.box.h;
                tr.prevTsNs = ts;
            }
        } else {
            tr.prevHeight = d.box.h;
            tr.prevTsNs = ts;
        }
        tr.box = d.box;
        tr.score = d.score;
        tr.lastTsNs = ts;
        ++tr.hits;
        tr.misses = 0;
    }
    for (std::size_t t = 0; t < tracks_.size(); ++t)
        if (!matched[t])
            ++tracks_[t].misses;
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const Track &t) { return t.misses > maxMisses_; }),
                  tracks_.end());
    for (std::size_t d = 0; d < dets.size(); ++d)
        if (!used[d]) {
            Track t;
            t.id = next_++;
            t.cls = dets[d].cls;
            t.score = dets[d].score;
            t.box = dets[d].box;
            t.lastTsNs = ts;
            t.hits = 1;
            t.prevHeight = dets[d].box.h;
            t.prevTsNs = ts;
            tracks_.push_back(t);
        }
    return tracks_;
}

bool Adas::inCorridor(const Box &b) const
{
    // The ego path: centred, half width `corridor` at the bottom, narrowing
    // toward the horizon (y = 0.4).
    const double y = std::clamp(b.bottom(), 0.4, 1.0);
    const double half = p_.corridor * (y - 0.4) / 0.6 + 0.02;
    return std::fabs(b.cx() - 0.5) <= half + b.w / 4;
}

bool Adas::allow(const std::string &key, uint64_t ts)
{
    const auto it = last_.find(key);
    const uint64_t gap = uint64_t(p_.repeat.count()) * 1000000ull;
    if (it != last_.end() && ts - it->second < gap)
        return false;
    last_[key] = ts;
    return true;
}

std::vector<Warning> Adas::evaluate(const std::vector<Track> &tracks, const std::vector<Lane> &lanes, const VehicleState &v, uint64_t ts)
{
    std::vector<Warning> out;
    // Below 30 km/h (or with the speed unknown) nothing is raised: in traffic
    // jams and car parks it would only be noise (FR04).
    if (!v.speedKnown || v.speedKmh < p_.minSpeedKmh)
        return out;
    // Forward collision: the nearest approaching vehicle in the corridor.
    const Track *lead = nullptr;
    for (const auto &t : tracks)
        if (p_.vehicles.count(t.cls) && t.hits >= 3 && t.ttc && inCorridor(t.box) && (!lead || t.box.bottom() > lead->box.bottom()))
            lead = &t;
    if (lead && *lead->ttc < p_.fcwTtcS && allow("fcw:" + std::to_string(lead->id), ts))
        out.push_back({ "fcw", *lead->ttc, lead->id });
    for (const auto &t : tracks)
        if (t.cls == "person" && t.hits >= 2 && t.ttc && *t.ttc < p_.pedestrianTtcS && inCorridor(t.box) &&
            allow("pedestrian:" + std::to_string(t.id), ts))
            out.push_back({ "pedestrian", *t.ttc, t.id });
    // Lane departure: the near end of a lane line close to the vehicle's
    // centre, on the side the indicator does not announce.
    for (const auto &l : lanes) {
        if (l.points.empty())
            continue;
        const double x = l.points.front().first;
        const bool left = x < 0.5;
        if (std::fabs(x - 0.5) < p_.ldwMargin) {
            if (left && !v.indicatorLeft && allow("ldw-left", ts))
                out.push_back({ "ldw-left", 0, l.id });
            if (!left && !v.indicatorRight && allow("ldw-right", ts))
                out.push_back({ "ldw-right", 0, l.id });
        }
    }
    return out;
}

bool insidePolygon(const std::vector<std::pair<double, double>> &poly, double x, double y)
{
    bool in = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
        const auto [xi, yi] = poly[i];
        const auto [xj, yj] = poly[j];
        if ((yi > y) != (yj > y) && x < (xj - xi) * (y - yi) / (yj - yi) + xi)
            in = !in;
    }
    return in;
}

namespace {
double side(const std::pair<double, double> &a, const std::pair<double, double> &b, double x, double y)
{
    return (b.first - a.first) * (y - a.second) - (b.second - a.second) * (x - a.first);
}
bool segmentsCross(std::pair<double, double> p1, std::pair<double, double> p2, std::pair<double, double> q1, std::pair<double, double> q2)
{
    const double d1 = side(q1, q2, p1.first, p1.second), d2 = side(q1, q2, p2.first, p2.second);
    const double d3 = side(p1, p2, q1.first, q1.second), d4 = side(p1, p2, q2.first, q2.second);
    return ((d1 > 0) != (d2 > 0)) && ((d3 > 0) != (d4 > 0));
}
} // namespace

std::vector<Event> Geometry::update(const std::vector<Track> &tracks)
{
    std::vector<Event> out;
    std::set<uint32_t> alive;
    for (const auto &t : tracks) {
        alive.insert(t.id);
        // The point a person or vehicle stands on: bottom centre.
        const std::pair<double, double> now { t.box.cx(), t.box.bottom() };
        for (const auto &z : zones_) {
            const bool in = insidePolygon(z.points, now.first, now.second);
            auto &was = inside_[{ t.id, z.name }];
            if (in != was)
                out.push_back({ in ? "enter" : "leave", z.name, t.id, t.cls, 0 });
            was = in;
        }
        if (const auto prev = lastPos_.find(t.id); prev != lastPos_.end())
            for (const auto &l : lines_)
                for (std::size_t i = 0; i + 1 < l.points.size(); ++i)
                    if (segmentsCross(prev->second, now, l.points[i], l.points[i + 1])) {
                        const int dir = side(l.points[i], l.points[i + 1], now.first, now.second) > 0 ? 1 : -1;
                        out.push_back({ "cross", l.name, t.id, t.cls, dir });
                        ++counts_[l.name][t.cls];
                    }
        lastPos_[t.id] = now;
    }
    for (auto it = lastPos_.begin(); it != lastPos_.end();)
        it = alive.count(it->first) ? std::next(it) : lastPos_.erase(it);
    return out;
}

double allowedFps(const std::string &kind, int level, double configured)
{
    if (level >= 3)
        return 0; // stopped
    if (kind == "adas")
        return level >= 2 ? std::min(configured, 10.0) : configured;
    if (level >= 2)
        return 0; // general paused
    return level >= 1 ? std::min(configured, 10.0) : configured;
}

} // namespace esca::vision
