#!/usr/bin/env python3
"""Holds pipelines open and records Vision1 signals for test/integration.sh.
Commands on stdin, one per line: create <name> <source> <kind> <plugin> [json opts],
lines <name> <x1> <y1> <x2> <y2>, stats <name>, destroy <name>, quit.
Prints signals as lines: results <pipe> <n objects>, warning <pipe> <type> <ttc>,
event <pipe> <type> <json>."""
import json, sys, threading
import dbus, dbus.mainloop.glib
from gi.repository import GLib
dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
bus = dbus.SessionBus()
v = dbus.Interface(bus.get_object("vn.sparc.esca.Vision1", "/vn/sparc/esca/Vision1"), "vn.sparc.esca.Vision1")
ids = {}
def out(*a): print(*a, flush=True)
bus.add_signal_receiver(lambda p, seq, ts, objs, lanes: out("results", p, len(objs), *(str(o[1]) for o in objs[:2])), "Results", "vn.sparc.esca.Vision1")
bus.add_signal_receiver(lambda p, t, ttc, tr: out("warning", p, t, "%.2f" % ttc), "Warning", "vn.sparc.esca.Vision1")
bus.add_signal_receiver(lambda p, t, d: out("event", p, t, json.dumps({k: (str(x) if isinstance(x, dbus.String) else int(x) if isinstance(x, (dbus.Int32, dbus.UInt32)) else x) for k, x in d.items()})), "Event", "vn.sparc.esca.Vision1")
def handle(line):
    w = line.split(None, 5)
    try:
        if w[0] == "create":
            opts = json.loads(w[5]) if len(w) > 5 else {}
            ids[w[1]] = str(v.CreatePipeline(w[2], w[3], w[4], dbus.Dictionary({k: x for k, x in opts.items()}, signature="sv")))
            out("created", w[1], ids[w[1]])
        elif w[0] == "lines":
            x1, y1, x2, y2 = map(float, line.split()[2:6])
            v.SetLines(ids[w[1]], [("gate", [(x1, y1), (x2, y2)])])
            out("lines", w[1])
        elif w[0] == "stats":
            s = v.GetStats(ids[w[1]])
            out("stats", w[1], json.dumps({k: (float(x) if isinstance(x, dbus.Double) else int(x) if isinstance(x, (dbus.UInt64, dbus.Int32)) else str(x)) for k, x in s.items()}))
        elif w[0] == "destroy":
            v.DestroyPipeline(ids[w[1]]); out("destroyed", w[1])
        elif w[0] == "quit":
            loop.quit()
    except dbus.DBusException as e:
        out("error", w[0], e.get_dbus_message())
    return False
def stdin():
    for line in sys.stdin:
        GLib.idle_add(handle, line.strip())
    GLib.idle_add(loop.quit)
loop = GLib.MainLoop()
threading.Thread(target=stdin, daemon=True).start()
out("ready")
loop.run()
