#!/usr/bin/env python
"""Start several simulated ArduCopter drones for the HIT GCS Swarm window.

Runs on Windows and Linux. It:
  1. finds the ArduPilot copter simulator (SITL), or downloads it from
     firmware.ardupilot.org (the same files Mission Planner uses on Windows);
  2. starts N drones (default 3) with system IDs 1..N, take-off spots
     15 m apart in a line, at the HIT home in Taxila unless you give another;
  3. by default joins them onto ONE UDP port (14550), the way an ESP32-S3
     or a multipoint radio would, so the Swarm window needs one link.

Then, in the HIT GCS:  Swarm tab -> Links: "UDP listen", Port 14550 -> Add link.
The drones appear one by one as their heartbeats arrive (about 10-20 s).

Examples (from the repository folder):
    python tools/run_swarm_sitl.py                      # 3 drones on UDP 14550
    python tools/run_swarm_sitl.py --drones 5
    python tools/run_swarm_sitl.py --link separate      # one TCP port per drone
    python tools/run_swarm_sitl.py --mirror 14551       # also feed Mission Planner (UDP 14551)
    python tools/run_swarm_sitl.py --home 33.6844,73.0479,500,0
On Windows you can also double-click SWARM_SITL.bat in the repository folder.

Stop with Ctrl+C: every drone is shut down. Parameters start fresh each run
(use --keep to keep what you changed). Needs only Python 3.8+, no packages.
"""
import argparse
import math
import os
import platform
import select
import shutil
import socket
import subprocess
import sys
import threading
import time
import urllib.request

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
WORK = os.path.join(ROOT, "swarm_sitl")
IS_WIN = platform.system() == "Windows"

WIN_BASE = "https://firmware.ardupilot.org/Tools/MissionPlanner/sitl/CopterStable/"
WIN_FILES = ["ArduCopter.elf", "cygwin1.dll", "cygatomic-1.dll", "cyggcc_s-1.dll",
             "cyggcc_s-seh-1.dll", "cyggomp-1.dll", "cygiconv-2.dll", "cygintl-8.dll",
             "cygquadmath-0.dll", "cygssp-0.dll", "cygstdc++-6.dll"]
LINUX_URL = "https://firmware.ardupilot.org/Copter/stable/SITL_x86_64_linux_gnu/arducopter"

# ArduPilot's default SITL copter parameters (Tools/autotest/default_params/copter.parm).
COPTER_PARM = """FRAME_TYPE 0
FS_THR_ENABLE 1
ATC_RAT_YAW_P 0.3
ATC_RAT_YAW_I 0.02
BATT_MONITOR 4
COMPASS_OFS_X 5
COMPASS_OFS_Y 13
COMPASS_OFS_Z -18
COMPASS_OFS2_X 5
COMPASS_OFS2_Y 13
COMPASS_OFS2_Z -18
COMPASS_OFS3_X 5
COMPASS_OFS3_Y 13
COMPASS_OFS3_Z -18
FENCE_RADIUS 150
FRAME_CLASS 1
RC1_MAX 2000
RC1_MIN 1000
RC1_TRIM 1500
RC2_MAX 2000
RC2_MIN 1000
RC2_TRIM 1500
RC3_MAX 2000
RC3_MIN 1000
RC3_TRIM 1500
RC4_MAX 2000
RC4_MIN 1000
RC4_TRIM 1500
RC5_MAX 2000
RC5_MIN 1000
RC5_TRIM 1500
RC6_MAX 2000
RC6_MIN 1000
RC6_TRIM 1500
RC7_MAX 2000
RC7_MIN 1000
RC7_OPTION 7
RC7_TRIM 1500
RC8_MAX 2000
RC8_MIN 1000
RC8_TRIM 1500
FLTMODE1 7
FLTMODE2 9
FLTMODE3 6
FLTMODE4 3
FLTMODE5 5
FLTMODE6 0
SIM_BARO_RND 0
INS_ACCOFFS_X 0.001
INS_ACCOFFS_Y 0.001
INS_ACCOFFS_Z 0.001
INS_ACCSCAL_X 1.001
INS_ACCSCAL_Y 1.001
INS_ACCSCAL_Z 1.001
INS_ACC2OFFS_X 0.001
INS_ACC2OFFS_Y 0.001
INS_ACC2OFFS_Z 0.001
INS_ACC2SCAL_X 1.001
INS_ACC2SCAL_Y 1.001
INS_ACC2SCAL_Z 1.001
INS_ACC3OFFS_X 0.000
INS_ACC3OFFS_Y 0.000
INS_ACC3OFFS_Z 0.000
INS_ACC3SCAL_X 1.000
INS_ACC3SCAL_Y 1.000
INS_ACC3SCAL_Z 1.000
MOT_THST_EXPO 0.65
MOT_THST_HOVER 0.39
MOT_BAT_VOLT_MIN 9.6
MOT_BAT_VOLT_MAX 12.8
"""


def say(msg=""):
    print(msg, flush=True)


# ------------------------------------------------------------ the simulator
def candidates():
    """Places a copter SITL may already be, best first."""
    out = []
    env = os.environ.get("SITL")
    if env:
        out.append(env)
    if IS_WIN:
        out.append(os.path.join(WORK, "bin", "ArduCopter.exe"))
        docs = os.path.join(os.path.expanduser("~"), "Documents", "Mission Planner", "sitl")
        out.append(os.path.join(docs, "ArduCopter.exe"))
    else:
        out.append(os.path.join(WORK, "bin", "arducopter"))
        found = shutil.which("arducopter")
        if found:
            out.append(found)
    return out


def usable(path):
    if not path or not os.path.isfile(path):
        return False
    if IS_WIN:      # the cygwin build needs its DLLs beside it
        return os.path.isfile(os.path.join(os.path.dirname(path), "cygwin1.dll"))
    return os.access(path, os.X_OK)


def download(url, dest):
    say(f"  downloading {url.rsplit('/', 1)[-1]} ...")
    tmp = dest + ".part"
    with urllib.request.urlopen(url, timeout=60) as r, open(tmp, "wb") as f:
        total = int(r.headers.get("Content-Length") or 0)
        got = 0
        while True:
            chunk = r.read(1 << 16)
            if not chunk:
                break
            f.write(chunk)
            got += len(chunk)
            if total > 2_000_000:
                print(f"\r    {got * 100 // total:3d} %", end="", flush=True)
        if total > 2_000_000:
            print()
    os.replace(tmp, dest)


def fetch_sitl(yes):
    bindir = os.path.join(WORK, "bin")
    os.makedirs(bindir, exist_ok=True)
    what = ("the Windows copter simulator from firmware.ardupilot.org (about 15 MB, "
            "the same files Mission Planner uses)" if IS_WIN else
            "the Linux copter simulator from firmware.ardupilot.org (about 7 MB)")
    if not yes:
        ans = input(f"No copter simulator found. Download {what} into {bindir}? [Y/n] ").strip().lower()
        if ans not in ("", "y", "yes"):
            sys.exit("Stopped. Give the simulator with --sitl PATH, or set SITL=PATH.")
    if IS_WIN:
        for name in WIN_FILES:
            dest = os.path.join(bindir, "ArduCopter.exe" if name == "ArduCopter.elf" else name)
            download(WIN_BASE + urllib.request.quote(name), dest)
        return os.path.join(bindir, "ArduCopter.exe")
    dest = os.path.join(bindir, "arducopter")
    download(LINUX_URL, dest)
    os.chmod(dest, 0o755)
    return dest


def find_sitl(path, yes):
    if path:
        if not os.path.isfile(path):
            sys.exit(f"--sitl {path}: no such file")
        return os.path.abspath(path)
    for c in candidates():
        if usable(c):
            return os.path.abspath(c)
    return fetch_sitl(yes)


# -------------------------------------------------------------- the drones
def offset(home, east_m, north_m):
    lat, lon = home[0], home[1]
    return (lat + north_m / 111320.0,
            lon + east_m / (111320.0 * math.cos(math.radians(lat))))


def start_drone(sitl, i, home, spacing, args):
    d = os.path.join(WORK, f"drone{i + 1}")
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "copter.parm"), "w") as f:
        f.write(COPTER_PARM)
    lat, lon = offset(home, i * spacing, 0.0)
    cmd = [sitl, "-I", str(i), "--sysid", str(i + 1), "--model", "quad",
           "--home", f"{lat:.7f},{lon:.7f},{home[2]:g},{home[3]:g}",
           "--defaults", "copter.parm", "--speedup", str(args.speedup),
           "--serial0", "tcp:0", "--serial1", "tcp:1", "--serial2", "tcp:2"]
    if not args.keep:
        cmd.insert(1, "-w")                       # fresh parameters every run
    log = open(os.path.join(d, "sitl.log"), "w")
    flags = subprocess.CREATE_NEW_PROCESS_GROUP if IS_WIN else 0
    p = subprocess.Popen(cmd, cwd=d, stdout=log, stderr=subprocess.STDOUT,
                         stdin=subprocess.DEVNULL, creationflags=flags)
    return p, d


def wait_port(port, proc, timeout=60):
    end = time.time() + timeout
    while time.time() < end:
        if proc.poll() is not None:
            return False
        try:
            socket.create_connection(("127.0.0.1", port), timeout=1).close()
            return True
        except OSError:
            time.sleep(0.5)
    return False


class SharedLink(threading.Thread):
    """Joins every drone onto one UDP stream, like one ground radio:
    everything a drone sends goes to the GCS port(s); everything a GCS sends
    goes to every drone (each acts only on messages for its system ID)."""
    daemon = True

    def __init__(self, tcp_ports, gcs_ports):
        super().__init__()
        self.tcp = []
        for p in tcp_ports:
            s = socket.create_connection(("127.0.0.1", p), timeout=10)
            s.setblocking(False)
            self.tcp.append(s)
        self.udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp.bind(("127.0.0.1", 0))
        self.udp.setblocking(False)
        self.gcs = [("127.0.0.1", p) for p in gcs_ports]
        self.up = self.down = 0

    def run(self):
        while True:
            try:
                r, _, _ = select.select(self.tcp + [self.udp], [], [], 0.5)
            except (OSError, ValueError):
                return
            for s in r:
                try:
                    if s is self.udp:
                        data, _ = s.recvfrom(65535)
                        self.down += len(data)
                        for t in self.tcp:
                            t.sendall(data)
                    else:
                        data = s.recv(65535)
                        if not data:
                            continue
                        self.up += len(data)
                        for g in self.gcs:
                            self.udp.sendto(data, g)
                except (BlockingIOError, ConnectionResetError, ConnectionRefusedError):
                    pass            # no GCS listening yet: drop, as a radio would


def main():
    ap = argparse.ArgumentParser(description="Start simulated drones for the HIT GCS Swarm window.")
    ap.add_argument("--drones", type=int, default=3, help="how many drones (1-10, default 3)")
    ap.add_argument("--home", default="33.675,72.95,520,0",
                    help="lat,lon,alt_m,heading of drone 1 (default: HIT Taxila)")
    ap.add_argument("--spacing", type=float, default=15.0,
                    help="metres between take-off spots, eastwards (default 15; keep it "
                         "above the Swarm window's 10 m separation limit)")
    ap.add_argument("--link", choices=["shared", "separate"], default="shared",
                    help="shared: all drones on one UDP port (default); separate: one TCP port each")
    ap.add_argument("--udp-port", type=int, default=14550, help="shared link UDP port (default 14550)")
    ap.add_argument("--mirror", type=int, action="append", default=[],
                    help="also send the shared stream to this UDP port (e.g. 14551 for Mission Planner)")
    ap.add_argument("--speedup", type=float, default=1, help="simulation speed (default 1 = real time)")
    ap.add_argument("--keep", action="store_true", help="keep parameters from the last run")
    ap.add_argument("--sitl", help="path to ArduCopter.exe / arducopter")
    ap.add_argument("--yes", action="store_true", help="download the simulator without asking")
    args = ap.parse_args()
    if not 1 <= args.drones <= 10:
        sys.exit("--drones must be 1-10")
    try:
        home = [float(x) for x in args.home.split(",")]
        assert len(home) == 4
    except (ValueError, AssertionError):
        sys.exit("--home must be lat,lon,alt,heading, e.g. 33.675,72.95,520,0")

    os.makedirs(WORK, exist_ok=True)
    sitl = find_sitl(args.sitl, args.yes)
    say(f"Simulator: {sitl}")
    if IS_WIN:
        say("(Windows may ask to allow ArduCopter.exe through the firewall: allow it on private networks.)")

    procs = []
    try:
        for i in range(args.drones):
            p, d = start_drone(sitl, i, home, args.spacing, args)
            procs.append((p, d))
            say(f"  drone {i + 1}: starting (system ID {i + 1}, TCP {5760 + 10 * i}-{5762 + 10 * i})")
        for i, (p, d) in enumerate(procs):
            if not wait_port(5762 + 10 * i, p):
                tail = open(os.path.join(d, "sitl.log")).read()[-1500:]
                sys.exit(f"\nDrone {i + 1} did not start. Its log ({d}\\sitl.log) ends:\n{tail}")

        say()
        say("=" * 64)
        if args.link == "shared":
            link = SharedLink([5762 + 10 * i for i in range(args.drones)], [args.udp_port] + args.mirror)
            link.start()
            say(f" {args.drones} drones running, all on ONE link: UDP port {args.udp_port}")
            say()
            say(" In the HIT GCS:  Swarm tab -> Links: 'UDP listen (Wi-Fi / mesh / forward)'")
            say(f"                  Port {args.udp_port} -> Add link")
            for m in args.mirror:
                say(f" Mission Planner: connect UDP, port {m} (it will see all drones)")
            say(" Do not also connect the GCS header to the same UDP port.")
        else:
            say(f" {args.drones} drones running, one TCP port each")
            say()
            say(" In the HIT GCS:  Swarm tab -> Links: 'TCP client', Host 127.0.0.1, and")
            for i in range(args.drones):
                say(f"                  Port {5762 + 10 * i} -> Add link   (drone {i + 1})")
        say()
        say(" Drones appear in 10-20 s. The first Arm may be refused with")
        say(" 'Need Position Estimate' until GPS settles (~30 s): wait and retry.")
        say(" Each drone's log: " + os.path.join(WORK, "droneN", "sitl.log"))
        say(" Press Ctrl+C here to stop all drones.")
        say("=" * 64)
        while True:
            time.sleep(1)
            for i, (p, d) in enumerate(procs):
                if p.poll() is not None:
                    say(f"\nDrone {i + 1} stopped (exit code {p.returncode}); see {d}/sitl.log")
                    return 1
    except KeyboardInterrupt:
        say("\nStopping drones ...")
    finally:
        for p, _ in procs:
            if p.poll() is None:
                p.terminate()
        for p, _ in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
    return 0


if __name__ == "__main__":
    sys.exit(main())
