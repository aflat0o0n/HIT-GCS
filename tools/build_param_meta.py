"""Distil ArduPilot's published parameter metadata into the small table the
Parameter screen's Options column needs.

The upstream apm.pdef.json is ~2 MB per vehicle and carries descriptions,
user levels, reboot flags and more. The Options column only ever needs three
things per parameter: the enumerated choices, the numeric range, and the
bitmask labels. Keeping only those makes a file small enough to ship, so the
GCS reads it from disk in the field instead of the internet.

Run:  python3 build_param_meta.py  > ../GCS_Project/param_meta.json
"""
import json
import sys
import urllib.request

VEHICLES = ["ArduCopter", "ArduPlane", "Rover", "ArduSub"]
URL = "https://autotest.ardupilot.org/Parameters/%s/apm.pdef.json"


def fetch(vehicle):
    with urllib.request.urlopen(URL % vehicle, timeout=120) as r:
        return json.loads(r.read().decode("utf-8"))


def distil(doc, out, stats):
    for group, params in doc.items():
        if not isinstance(params, dict):
            continue
        for name, meta in params.items():
            if not isinstance(meta, dict):
                continue
            entry = out.setdefault(name, {})
            values = meta.get("Values")
            if isinstance(values, dict) and values:
                # int-sort the keys so a dropdown reads 0,1,2,10 not 0,1,10,2
                try:
                    items = sorted(values.items(), key=lambda kv: float(kv[0]))
                except (TypeError, ValueError):
                    items = sorted(values.items())
                entry["v"] = [[k, str(t)] for k, t in items]
                stats["values"] += 1
            rng = meta.get("Range")
            if isinstance(rng, dict) and "low" in rng and "high" in rng:
                entry["r"] = [str(rng["low"]), str(rng["high"])]
                stats["range"] += 1
            bits = meta.get("Bitmask")
            if isinstance(bits, dict) and bits:
                try:
                    items = sorted(bits.items(), key=lambda kv: float(kv[0]))
                except (TypeError, ValueError):
                    items = sorted(bits.items())
                entry["b"] = [[k, str(t)] for k, t in items]
                stats["bitmask"] += 1
            units = meta.get("Units")
            if units:
                entry["u"] = str(units)
            if not entry:
                out.pop(name, None)


def main():
    out, stats = {}, {"values": 0, "range": 0, "bitmask": 0}
    for v in VEHICLES:
        sys.stderr.write("fetching %s...\n" % v)
        try:
            distil(fetch(v), out, stats)
        except Exception as e:                       # noqa: BLE001
            sys.stderr.write("  skipped %s: %s\n" % (v, e))
    sys.stderr.write("%d parameters, %d with values, %d with range, "
                     "%d with bitmask\n"
                     % (len(out), stats["values"], stats["range"],
                        stats["bitmask"]))
    json.dump(out, sys.stdout, separators=(",", ":"), sort_keys=True)


if __name__ == "__main__":
    main()
