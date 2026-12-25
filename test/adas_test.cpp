// Tests of tracking, TTC, ADAS warnings, zones and lines, load shedding.

#include <cmath>

#include "adas.hpp"
#include "check.hpp"

using namespace esca::vision;

namespace {
const uint64_t ms = 1000000ull;
Sighting car(double h, double cx = 0.5, double bottom = 0.9)
{
    return { "car", 0.9, { cx - h * 0.7, bottom - h, h * 1.4, h } };
}
} // namespace

TEST("IoU")
{
    CHECK(iou({ 0, 0, 1, 1 }, { 0, 0, 1, 1 }) == 1.0);
    CHECK(iou({ 0, 0, 1, 1 }, { 2, 2, 1, 1 }) == 0.0);
    CHECK(std::fabs(iou({ 0, 0, 2, 1 }, { 1, 0, 2, 1 }) - 1.0 / 3) < 1e-9);
}

TEST("tracks keep their id, expire after misses, ttc from box growth")
{
    Tracker t(0.3, 2);
    t.update({ car(0.10) }, 0);
    const uint32_t id = t.tracks()[0].id;
    // The box grows 5 % every 100 ms: TTC = 0.1 / 0.05 = 2 s.
    double h = 0.10;
    for (int i = 1; i <= 10; ++i) {
        h *= 1.05;
        t.update({ car(h) }, uint64_t(i) * 100 * ms);
    }
    CHECK(t.tracks().size() == 1 && t.tracks()[0].id == id && t.tracks()[0].hits == 11);
    CHECK(t.tracks()[0].ttc && std::fabs(*t.tracks()[0].ttc - 2.0) < 0.1);
    // A receding car has no TTC.
    for (int i = 11; i <= 14; ++i) {
        h *= 0.97;
        t.update({ car(h) }, uint64_t(i) * 100 * ms);
    }
    CHECK(!t.tracks()[0].ttc);
    t.update({}, 1500 * ms);
    t.update({}, 1600 * ms);
    CHECK(t.tracks().size() == 1);
    t.update({}, 1700 * ms);
    CHECK(t.tracks().empty());
    t.update({ { "person", 0.8, { 0.1, 0.5, 0.05, 0.2 } } }, 1800 * ms);
    CHECK(t.tracks()[0].id != id);
}

TEST("FCW: lead vehicle approaching, suppressed below 30 km/h, once per 2 s")
{
    Tracker t;
    Adas a;
    VehicleState v { 60, true, false, false };
    double h = 0.10;
    int fcw = 0;
    uint64_t first = 0;
    for (int i = 0; i <= 40; ++i) { // 4 s closing at 1.5 s TTC
        h *= 1.0 + 0.1 / 1.5;
        const auto w = a.evaluate(t.update({ car(h), car(0.05, 0.15, 0.6) }, uint64_t(i) * 100 * ms), {}, v, uint64_t(i) * 100 * ms);
        for (const auto &x : w)
            if (x.type == "fcw") {
                if (!fcw)
                    first = uint64_t(i) * 100;
                ++fcw;
                CHECK(x.ttc < 2.5);
            }
    }
    CHECK(fcw == 2 && first <= 500); // at 0 s… and again after 2 s, not every frame (QA04)
    Tracker t2;
    Adas slow;
    VehicleState jam { 20, true, false, false };
    h = 0.1;
    bool any = false;
    for (int i = 0; i <= 20; ++i) {
        h *= 1.07;
        any = any || !slow.evaluate(t2.update({ car(h) }, uint64_t(i) * 100 * ms), {}, jam, uint64_t(i) * 100 * ms).empty();
    }
    CHECK(!any);
    Tracker t3;
    Adas side;
    h = 0.1;
    any = false;
    for (int i = 0; i <= 20; ++i) { // approaching but in the next lane
        h *= 1.07;
        any = any || !side.evaluate(t3.update({ car(h, 0.1) }, uint64_t(i) * 100 * ms), {}, v, uint64_t(i) * 100 * ms).empty();
    }
    CHECK(!any);
}

TEST("LDW: drifting onto a line without the indicator")
{
    Adas a;
    VehicleState v { 80, true, false, false };
    const std::vector<Lane> drifting { { 1, { { 0.46, 1.0 }, { 0.48, 0.6 } } } };
    auto w = a.evaluate({}, drifting, v, 0);
    CHECK(w.size() == 1 && w[0].type == "ldw-left");
    CHECK(a.evaluate({}, drifting, v, 500 * ms).empty()); // hysteresis
    VehicleState signalled { 80, true, true, false };
    Adas b;
    CHECK(b.evaluate({}, drifting, signalled, 0).empty());
    CHECK(b.evaluate({}, { { 2, { { 0.2, 1.0 }, { 0.4, 0.6 } } } }, v, 0).empty()); // centred
}

TEST("zones and lines: enter, leave, cross with direction and counts")
{
    Geometry g;
    g.setZones({ { "door", { { 0.0, 0.0 }, { 0.5, 0.0 }, { 0.5, 1.0 }, { 0.0, 1.0 } } } });
    g.setLines({ { "gate", { { 0.6, 0.0 }, { 0.6, 1.0 } } } });
    Track t;
    t.id = 7;
    t.cls = "person";
    t.box = { 0.2, 0.5, 0.1, 0.2 };
    auto e = g.update({ t });
    CHECK(e.size() == 1 && e[0].type == "enter" && e[0].name == "door");
    t.box.x = 0.52; // bottom centre at 0.57: out of the zone, before the line
    e = g.update({ t });
    CHECK(e.size() == 1 && e[0].type == "leave");
    t.box.x = 0.7;
    e = g.update({ t });
    CHECK(e.size() == 1 && e[0].type == "cross" && e[0].name == "gate" && g.counts().at("gate").at("person") == 1);
    t.box.x = 0.4;
    e = g.update({ t });
    CHECK(e.size() == 2 && e[0].type == "enter" && e[1].type == "cross" && e[1].direction != 0);
    CHECK(insidePolygon({ { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 } }, 0.5, 0.5) && !insidePolygon({ { 0, 0 }, { 1, 0 }, { 1, 1 } }, 0.1, 0.9));
}

TEST("load shedding by level")
{
    CHECK(allowedFps("adas", 0, 30) == 30 && allowedFps("adas", 1, 30) == 30 && allowedFps("adas", 2, 30) == 10 && allowedFps("adas", 3, 30) == 0);
    CHECK(allowedFps("general", 0, 30) == 30 && allowedFps("general", 1, 30) == 10 && allowedFps("general", 2, 30) == 0);
}

int main() { return check::run_all(); }
