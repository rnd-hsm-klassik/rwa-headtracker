#!/usr/bin/env python3
"""Acceptance test for the RWAHT >= 0.3.0 dual heading protocol.

Run against a powered, advertising unit (keep it still during the run;
the test cross-checks binary quaternion angles against the ASCII stream):

    python3 tools/ble-test.py            # first rwaht* found
    python3 tools/ble-test.py rwaht65    # a specific unit

Needs the `bleak` package (`pip install bleak`), and Bluetooth permission
for the terminal app (System Settings -> Privacy & Security -> Bluetooth).

Phases (single connection unless noted):
  A: subscribe ASCII (713D0002) only  -> legacy stream (rate depends on the
     connection interval; ~66 Hz measured on macOS, ~50 Hz typical on iOS)
  B: subscribe binary (713D0005) too  -> binary ~100 Hz wins, ASCII goes
     quiet (a few stray ASCII frames within the CCCD round-trip are normal)
  C: unsubscribe binary               -> ASCII resumes
  D: reconnect, ASCII only            -> CCCD reset on disconnect works
Binary frames are checked for length, seq continuity, t_dev_ms deltas and
the canonical quat->azimuth/elevation math (PROJECT-PLAN.md par. 5.5).
"""
import asyncio, math, statistics, struct, sys, time

from bleak import BleakClient, BleakScanner

SERVICE = "713D0000-503E-4C75-BA94-3148F18D941E"
CH_ASCII = "713D0002-503E-4C75-BA94-3148F18D941E"
CH_BIN = "713D0005-503E-4C75-BA94-3148F18D941E"

PHASE_S = 5.0


class Capture:
    def __init__(self):
        self.ascii_frames = []  # (t, bytes)
        self.bin_frames = []    # (t, bytes)

    def on_ascii(self, _c, data: bytearray):
        self.ascii_frames.append((time.monotonic(), bytes(data)))

    def on_bin(self, _c, data: bytearray):
        self.bin_frames.append((time.monotonic(), bytes(data)))


def rate(frames, dur):
    return len(frames) / dur


def decode_bin(payload):
    seq, t_dev_ms, qi, qj, qk, qw, laz = struct.unpack("<HIhhhhh", payload)
    return seq, t_dev_ms, qi / 16384.0, qj / 16384.0, qk / 16384.0, qw / 16384.0, laz / 100.0


def quat_to_angles(qi, qj, qk, qw):
    # Canonical math, PROJECT-PLAN.md par. 5.5
    az = -math.atan2(2 * (qi * qj + qk * qw), qi * qi - qj * qj - qk * qk + qw * qw) * 180 / math.pi
    if az < 0:
        az += 360
    el = -math.atan2(2 * (qj * qk + qi * qw), -qi * qi - qj * qj + qk * qk + qw * qw) * 180 / math.pi
    return az, el


def ascii_stats(frames, label):
    n = len(frames)
    hz = rate(frames, PHASE_S)
    print(f"  {label}: {n} ASCII notifies in {PHASE_S:.0f} s = {hz:.1f} Hz")
    bad = [f for _, f in frames if len(f.split()) != 4]
    if bad:
        print(f"  !! {len(bad)} malformed ASCII frames, e.g. {bad[0]!r}")
    if frames:
        yaws = [int(f.split()[0]) for _, f in frames]
        pitches = [int(f.split()[1]) for _, f in frames]
        print(f"    sample: {frames[-1][1].decode()!r}  yaw range {min(yaws)}..{max(yaws)}, pitch range {min(pitches)}..{max(pitches)}")
    return hz


def bin_stats(frames):
    n = len(frames)
    hz = rate(frames, PHASE_S)
    print(f"  binary: {n} notifies in {PHASE_S:.0f} s = {hz:.1f} Hz")
    bad = [p for _, p in frames if len(p) != 16]
    print(f"    frame length != 16: {len(bad)}")
    decoded = [decode_bin(p) for _, p in frames if len(p) == 16]
    seqs = [d[0] for d in decoded]
    gaps = sum(1 for a, b in zip(seqs, seqs[1:]) if (b - a) % 65536 != 1)
    tdev = [d[1] for d in decoded]
    dts = [(b - a) for a, b in zip(tdev, tdev[1:]) if b > a]
    wall_dts = [(b - a) * 1000 for (a, _), (b, _) in zip(frames, frames[1:])]
    print(f"    seq: {seqs[0]}..{seqs[-1]}, non-consecutive steps: {gaps}")
    if dts:
        print(f"    t_dev_ms delta: median {statistics.median(dts):.1f} ms, mean {statistics.mean(dts):.1f} ms, min {min(dts)}, max {max(dts)}")
    if wall_dts:
        print(f"    wall-clock delta: median {statistics.median(wall_dts):.1f} ms, p95 {sorted(wall_dts)[int(len(wall_dts)*0.95)]:.1f} ms")
    norms = [math.sqrt(d[2]**2 + d[3]**2 + d[4]**2 + d[5]**2) for d in decoded]
    print(f"    quat norm: {min(norms):.4f}..{max(norms):.4f}")
    az, el = quat_to_angles(*decoded[-1][2:6])
    print(f"    last frame -> azimuth {az:.2f} deg, elevation {el:.2f} deg, linAccelZ {decoded[-1][6]:.2f} m/s^2")
    return hz, decoded


async def main():
    want = sys.argv[1] if len(sys.argv) > 1 else None
    print(f"scanning for {want or 'rwaht*'} ...")
    dev = None
    found = await BleakScanner.discover(timeout=8.0, service_uuids=[SERVICE.lower()])
    for d in found:
        if want:
            if d.name == want:
                dev = d
                break
        elif d.name and d.name.startswith("rwaht"):
            dev = d
            break
    if not dev and not want and found:
        # name may be in scan response only; fall back to service-uuid match
        dev = found[0]
    if not dev:
        sys.exit("no headtracker found")
    print(f"found: {dev.name} [{dev.address}]")

    cap = Capture()
    ok = True

    async with BleakClient(dev) as client:
        uuids = [c.uuid.upper() for s in client.services for c in s.characteristics]
        print(f"characteristics on {SERVICE[:8]}: {[u for u in uuids if u.startswith('713D')]}")
        assert CH_ASCII in uuids, "ASCII characteristic missing"
        assert CH_BIN in uuids, "binary characteristic missing"

        print(f"\nPhase A - ASCII only ({PHASE_S:.0f} s)")
        await client.start_notify(CH_ASCII, cap.on_ascii)
        await asyncio.sleep(PHASE_S)
        a_frames = cap.ascii_frames[:]
        a_hz = ascii_stats(a_frames, "ascii")
        if not (30 <= a_hz <= 90):
            ok = False
            print("  !! ASCII rate out of expected ~50-66 Hz band")

        print(f"\nPhase B - binary subscribed as well ({PHASE_S:.0f} s): binary must win")
        cap.ascii_frames.clear()
        t_sub = time.monotonic()
        await client.start_notify(CH_BIN, cap.on_bin)
        await asyncio.sleep(PHASE_S)
        b_hz, decoded = bin_stats(cap.bin_frames)
        # The CCCD write needs a connection-event round-trip to reach the
        # firmware, so a few ASCII frames during the switchover are physics,
        # not a leak. Only frames after the grace window count as failure.
        GRACE_S = 0.5
        stray = [(t - t_sub, f) for t, f in cap.ascii_frames]
        late = [x for x in stray if x[0] > GRACE_S]
        if stray:
            offs = ", ".join(f"{o*1000:.0f}" for o, _ in stray[:10])
            print(f"    ASCII during switchover: {len(stray)} frame(s) at [{offs}] ms after subscribe")
        print(f"    ASCII notifies after {GRACE_S*1000:.0f} ms grace: {len(late)} (expect 0)")
        if late:
            ok = False
        if not (85 <= b_hz <= 115):
            ok = False
            print("  !! binary rate out of expected ~100 Hz band")

        # angle cross-check: compare last binary frame vs last ASCII frame of
        # phase A (headset assumed stationary during the test)
        az, el = quat_to_angles(*decoded[-1][2:6])
        last_ascii = a_frames[-1][1].split()
        d_az = min(abs(az - int(last_ascii[0])), 360 - abs(az - int(last_ascii[0])))
        d_el = abs(el - int(last_ascii[1]))
        print(f"    angle cross-check vs ASCII: d_azimuth {d_az:.2f} deg, d_elevation {d_el:.2f} deg")
        if d_az > 5 or d_el > 5:
            print("  !! angle mismatch > 5 deg (was the headset moved?)")

        print(f"\nPhase C - unsubscribe binary ({PHASE_S:.0f} s): ASCII must resume")
        await client.stop_notify(CH_BIN)
        cap.ascii_frames.clear()
        cap.bin_frames.clear()
        await asyncio.sleep(PHASE_S)
        c_hz = ascii_stats(cap.ascii_frames, "ascii")
        print(f"    binary notifies after unsubscribe: {len(cap.bin_frames)} (expect 0)")
        if cap.bin_frames or not (30 <= c_hz <= 90):
            ok = False

    print("\nPhase D - reconnect, ASCII only: CCCD reset check")
    cap.ascii_frames.clear()
    cap.bin_frames.clear()
    async with BleakClient(dev) as client:
        await client.start_notify(CH_ASCII, cap.on_ascii)
        await asyncio.sleep(PHASE_S)
        d_hz = ascii_stats(cap.ascii_frames, "ascii")
        print(f"    binary notifies (never subscribed): {len(cap.bin_frames)} (expect 0)")
        if cap.bin_frames or not (30 <= d_hz <= 90):
            ok = False
            print("  !! ASCII did not resume cleanly after reconnect")

    print("\nRESULT:", "PASS" if ok else "FAIL")
    sys.exit(0 if ok else 1)


asyncio.run(main())
