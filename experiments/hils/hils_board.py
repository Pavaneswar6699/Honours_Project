#!/usr/bin/env python3
"""Talk to the PX4 flight controller for HILS (SIH) over USB, from inside the HILS container (pymavlink).

Run through the container (host):
    CONT=uav_hils env/run_in_container.sh experiments/hils/hils_board.py <command> [args]
Commands:
    info                    wait for the board, print PX4 version, airframe and the HILS-relevant parameters
    flash FILE.px4          flash firmware (wraps PX4's Tools/px_uploader.py; the board reboots into the bootloader)
    setup quad|fw           select the SIH airframe (1100 / 1101), reboot, set the test parameters, reboot, verify
    shell "CMD"             run one NSH command on the board (e.g. "param show SYS_AUTOSTART", "ver all")
    reboot                  reboot the board and wait until it is back
    logs DEST [--last N]    download the newest N ULogs over MAVLink (no SD-card reader needed) into DEST
Options: --port (default: first /dev/serial/by-id/* else /dev/ttyACM0; or a pymavlink URL such as udpin:0.0.0.0:14540
for testing against SITL), --baud 921600 (ignored by USB CDC).

Uses PX4's MAVLink shell (SERIAL_CONTROL, device 10, same messages as Tools/mavlink_shell.py), so `param set` gets
the parameter type right without QGroundControl. No files are written.
"""
import argparse
import glob
import os
import re
import subprocess
import sys
import time

AIRFRAME = {"quad": 1100, "fw": 1101}  # 1100_rc_quad_x_sih.hil, 1101_rc_plane_sih.hil (both set SYS_HITL 2)
# Same conditions as the SILS runs (PX4 posix rcS defaults + run_batch.py), so HILS-SIH vs SILS-SIH compares hardware only
COMMON = {
    "COM_RC_IN_MODE": 1,        # SITL default: no RC transmitter expected (offboard only)
    "CBRK_USB_CHK": 197848,     # allow arming while powered by USB (the SIH SITL airframes set the same breaker)
    "NAV_DLL_ACT": 0,           # run_batch.py sets this every run
    "SDLOG_MODE": 1,            # SITL default: log from boot until disarm -> one ULog per run
    "SDLOG_PROFILE": 131,       # SITL default logging profile; ground truth is added because SYS_HITL >= 1
    "EKF2_REQ_GPS_H": 0.5,      # SITL default GPS accuracy requirement
}
EXTRA = {
    "quad": {},
    # v1.15.4 sih.cpp applies the elevator with the opposite sign (results.md section 4). SITL 10041 needs
    # CA_SV_CS1_TRQ_P -1 for that, but the hardware airframe 1101 already compensates: HIL_ACT_REV 2 negates output 2
    # (elevator) in mixer_module.cpp. So keep the airframe's +1 here (setting -1 flips it twice: the plane never
    # leaves the runway - seen on the Pixhawk 1 on 2026-12-07). Effective elevator sign = fw_sih's.
    # FW_USE_AIRSPD 1 = airspeed used, like fw_sih.
    "fw": {"CA_SV_CS1_TRQ_P": 1, "HIL_ACT_REV": 2, "FW_USE_AIRSPD": 1},
}
PX4_TOOLS = "/root/px4_work/PX4-Autopilot/Tools"


def find_port():
    ids = sorted(glob.glob("/dev/serial/by-id/*"))
    for p in ids:
        if re.search(r"px4|pixhawk|holybro|cuav|fmu", p, re.I):
            return p
    if ids:
        return ids[0]
    acm = sorted(glob.glob("/dev/ttyACM*"))
    return acm[0] if acm else None


class Board:
    def __init__(self, port, baud=921600, timeout=60):
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.port = port
        t0 = time.time()
        while True:
            try:
                self.mav = mavutil.mavlink_connection(port, baud=baud, autoreconnect=True)
                break
            except Exception as e:  # device not there yet (rebooting / ModemManager probing it)
                if time.time() - t0 > timeout:
                    raise RuntimeError(f"cannot open {port}: {e}")
                time.sleep(1)
        self.mav.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS, mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)
        hb = self.mav.wait_heartbeat(timeout=timeout)
        if hb is None:
            raise RuntimeError(f"no MAVLink heartbeat on {port} within {timeout} s")

    def _send(self, payload):
        ml = self.mavutil.mavlink
        self.mav.mav.serial_control_send(ml.SERIAL_CONTROL_DEV_SHELL,
                                         ml.SERIAL_CONTROL_FLAG_EXCLUSIVE | ml.SERIAL_CONTROL_FLAG_RESPOND,
                                         0, 0, len(payload), list(payload) + [0] * (70 - len(payload)))

    def shell(self, cmd, wait=1.5):
        """Run one NSH command, return its output text (prompt and echo stripped)."""
        data = (cmd + "\n").encode()
        while data:
            chunk, data = data[:70], data[70:]
            self._send(chunk)
        out, t_end = "", time.time() + wait
        while time.time() < t_end:
            m = self.mav.recv_match(type="SERIAL_CONTROL", blocking=True, timeout=0.1)
            if m is not None and m.count:
                out += bytes(m.data[:m.count]).decode(errors="replace")
                t_end = max(t_end, time.time() + 0.3)  # keep reading while output still arrives
            elif m is None:
                self._send(b"")  # poll for more output (empty request), as mavlink_shell.py does
        lines = [ln for ln in out.replace("\r", "").split("\n")
                 if ln.strip() and not ln.strip().startswith(("nsh>", "pxh>")) and ln.strip() != cmd]
        return "\n".join(lines)

    def param_get(self, name):
        out = self.shell(f"param show -q {name}", wait=1.0)
        vals = re.findall(r"-?\d+(?:\.\d+)?", out)
        return vals[-1] if vals else None

    def param_set(self, name, value):
        self.shell(f"param set {name} {value}", wait=1.0)
        got = self.param_get(name)
        ok = got is not None and float(got) == float(value)
        print(f"  {name:16s} = {value:<10} read back {got} {'OK' if ok else 'MISMATCH'}")
        return ok

    def close(self):
        try:
            self.mav.mav.serial_control_send(self.mavutil.mavlink.SERIAL_CONTROL_DEV_SHELL, 0, 0, 0, 0, [0] * 70)
            self.mav.close()
        except Exception:
            pass


def reboot_and_wait(port, baud, settle=20):
    b = Board(port, baud)
    print("rebooting board ...")
    try:
        b.shell("reboot", wait=0.5)
    except Exception:  # expected: the USB serial device vanishes as the board reboots
        pass
    b.close()
    time.sleep(5)  # USB disconnects; the device node disappears and comes back
    t0 = time.time()
    while time.time() - t0 < 60:
        p = port if ":" in port else (find_port() or port)
        try:
            b = Board(p, baud, timeout=10)
            b.close()
            print(f"board back on {p} after {time.time() - t0 + 5:.0f} s; waiting {settle} s for PX4 to settle")
            time.sleep(settle)
            return p
        except Exception:
            time.sleep(2)
    raise RuntimeError("board did not come back within 60 s after reboot")


def info(port, baud):
    b = Board(port, baud)
    print(b.shell("ver all", wait=2.0))
    for name in ["SYS_AUTOSTART", "SYS_HITL", "SIH_VEHICLE_TYPE"] + list(COMMON) + list(EXTRA["fw"]):
        print(f"  {name:16s} {b.param_get(name)}")
    b.close()


def setup(port, baud, vehicle):
    b = Board(port, baud)
    cur = b.param_get("SYS_AUTOSTART")
    target = AIRFRAME[vehicle]
    if cur is None or int(float(cur)) != target:
        print(f"SYS_AUTOSTART {cur} -> {target}; resetting parameters to that airframe's defaults")
        b.shell("param reset_all", wait=2.0)
        b.param_set("SYS_AUTOSTART", target)
        b.close()
        port = reboot_and_wait(port, baud, settle=10)
        b = Board(port, baud)
    print(f"setting test parameters for {vehicle}:")
    ok = all([b.param_set(k, v) for k, v in {**COMMON, **EXTRA[vehicle]}.items()])
    hitl = b.param_get("SYS_HITL")
    print(f"  SYS_HITL = {hitl} (must be 2 for SIH)")
    b.close()
    port = reboot_and_wait(port, baud, settle=5)
    b = Board(port, baud)
    final = {k: b.param_get(k) for k in ["SYS_AUTOSTART", "SYS_HITL"] + list({**COMMON, **EXTRA[vehicle]})}
    b.close()
    print("after reboot:", final)
    if not ok or str(hitl).split(".")[0] != "2":
        sys.exit("setup NOT complete - see MISMATCH lines above")
    print(f"board ready for HILS-SIH ({vehicle}, airframe {target})")


def flash(port, fw_file):
    if not os.path.exists(fw_file):
        sys.exit(f"firmware file not found: {fw_file}")
    # the by-id name changes when the board enters its bootloader (e.g. ..._Pixhawk1 -> ..._fmuv3-BL), so let
    # px_uploader glob for any serial device rather than waiting for the old name
    port = f"{port},/dev/serial/by-id/*,/dev/ttyACM*"
    cmd = [sys.executable, os.path.join(PX4_TOOLS, "px_uploader.py"), "--port", port,
           "--baud-flightstack", "57600,115200,921600", fw_file]
    print(" ".join(cmd))
    sys.exit(subprocess.call(cmd))


def download_logs(port, baud, dest, last=10, chunk=90 * 100):
    """MAVLink log protocol (LOG_REQUEST_LIST -> LOG_ENTRY, LOG_REQUEST_DATA -> LOG_DATA, 90 bytes each), the same
    one QGroundControl uses. Missing packets are re-requested. Files: DEST/log_<id>_<utc>.ulg."""
    b = Board(port, baud)
    m, ts, tc = b.mav, b.mav.target_system, b.mav.target_component
    m.mav.log_request_list_send(ts, tc, 0, 0xFFFF)
    entries, t_end = {}, time.time() + 10
    while time.time() < t_end:
        e = m.recv_match(type="LOG_ENTRY", blocking=True, timeout=1)
        if e is None:
            continue
        if e.num_logs == 0:
            break
        entries[e.id] = e
        if len(entries) >= e.num_logs:
            break
    if not entries:
        sys.exit("board reports no logs")
    os.makedirs(dest, exist_ok=True)
    pick = sorted(entries)[-last:]
    print(f"{len(entries)} logs on the board; downloading ids {pick}")
    for lid in pick:
        e = entries[lid]
        name = os.path.join(dest, f"log_{lid:03d}_{e.time_utc}.ulg")
        if os.path.exists(name) and os.path.getsize(name) == e.size:
            print(f"  {os.path.basename(name)} already complete")
            continue
        buf, have = bytearray(e.size), set()
        t0, ofs = time.time(), 0
        while ofs < e.size:
            n = min(chunk, e.size - ofs)
            want = set(range(ofs, ofs + n, 90))
            for _attempt in range(8):
                missing = sorted(want - have)
                if not missing:
                    break
                lo, hi = missing[0], min(missing[-1] + 90, e.size)
                m.mav.log_request_data_send(ts, tc, lid, lo, hi - lo)
                t_last = time.time()
                while time.time() - t_last < 1.0:
                    d = m.recv_match(type="LOG_DATA", blocking=True, timeout=0.5)
                    if d is None or d.id != lid:
                        continue
                    t_last = time.time()
                    buf[d.ofs:d.ofs + d.count] = bytes(d.data[:d.count])
                    have.add(d.ofs)
                    if want <= have:
                        break
            if not want <= have:
                sys.exit(f"log {lid}: could not get bytes {ofs}..{ofs + n} after retries")
            ofs += n
            print(f"\r  log {lid}: {ofs / e.size * 100:5.1f} % of {e.size / 1e6:.1f} MB "
                  f"({ofs / max(1e-3, time.time() - t0) / 1e3:.0f} kB/s)", end="", flush=True)
        with open(name, "wb") as fh:
            fh.write(buf)
        print(f"\n  wrote {name}")
    m.mav.log_request_end_send(ts, tc)
    b.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("command", choices=["info", "flash", "setup", "shell", "reboot", "logs"])
    ap.add_argument("arg", nargs="?")
    ap.add_argument("--port", default=None)
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--last", type=int, default=10, help="logs: how many of the newest logs to download")
    a = ap.parse_args()
    port = a.port or find_port()
    if port is None:
        sys.exit("no board found (/dev/serial/by-id/*, /dev/ttyACM*): plug it in by USB and wait ~10 s")
    print(f"port: {port}")
    if a.command == "info":
        info(port, a.baud)
    elif a.command == "flash":
        flash(port, a.arg or "")
    elif a.command == "setup":
        if a.arg not in AIRFRAME:
            sys.exit("setup needs 'quad' or 'fw'")
        setup(port, a.baud, a.arg)
    elif a.command == "shell":
        b = Board(port, a.baud)
        print(b.shell(a.arg or "help", wait=2.0))
        b.close()
    elif a.command == "reboot":
        reboot_and_wait(port, a.baud)
    elif a.command == "logs":
        download_logs(port, a.baud, a.arg or "hils_logs", a.last)


if __name__ == "__main__":
    main()
