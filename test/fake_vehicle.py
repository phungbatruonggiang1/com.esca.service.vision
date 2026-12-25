#!/usr/bin/env python3
"""Vehicle1 at 60 km/h and Guard1 whose level follows file argv[1]."""
import sys
import dbus, dbus.mainloop.glib, dbus.service
from gi.repository import GLib
dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
bus = dbus.SessionBus()
names = [dbus.service.BusName(n, bus) for n in ("vn.sparc.esca.Vehicle1", "vn.sparc.esca.Guard1")]
class Vehicle(dbus.service.Object):
    @dbus.service.method("vn.sparc.esca.Vehicle1", in_signature="as")
    def Subscribe(self, names):
        GLib.timeout_add(100, lambda: self.Changed("speed_kmh", dbus.Double(60, variant_level=1), dbus.UInt64(0)) and False)
    @dbus.service.signal("vn.sparc.esca.Vehicle1", signature="svt")
    def Changed(self, name, value, ts): pass
class Guard(dbus.service.Object):
    level = 0
    @dbus.service.method("vn.sparc.esca.Guard1", out_signature="uas")
    def GetLevel(self): return dbus.UInt32(Guard.level), dbus.Array([], signature="s")
    @dbus.service.signal("vn.sparc.esca.Guard1", signature="uuas")
    def LevelChanged(self, level, previous, reasons): pass
v = Vehicle(bus, "/vn/sparc/esca/Vehicle1")
g = Guard(bus, "/vn/sparc/esca/Guard1")
def poll():
    try: want = int(open(sys.argv[1]).read())
    except (OSError, ValueError): return True
    if want != Guard.level:
        prev, Guard.level = Guard.level, want
        g.LevelChanged(dbus.UInt32(want), dbus.UInt32(prev), dbus.Array(["t"], signature="s"))
    return True
GLib.timeout_add(100, poll)
print("ready", flush=True)
GLib.MainLoop().run()
