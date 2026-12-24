"""Project BNEAT Ground Station — Binary Telemetry Generator & UDP Streamer.

Generates a full two-stage >30 km flight as real 36-byte BNEAT-TLM v1 packets,
saves a .tlm binary log (loadable in gnd/mission_control.html), and/or streams over UDP.
"""

from __future__ import annotations

import argparse
import math
import socket
import time
from pathlib import Path

from gnd.decoder import DecodedPacket, FLIGHT_STATE_NAMES

LAUNCH_LAT = 26.9124
LAUNCH_LON = 70.9120
METERS_PER_DEG_LAT = 111132.0
METERS_PER_DEG_LON = 111320.0 * math.cos(math.radians(LAUNCH_LAT))


def _speed_of_sound(alt_m: float) -> float:
    if alt_m < 11000:
        return 340.3 - 0.00405 * alt_m
    if alt_m < 20000:
        return 295.1
    if alt_m < 32000:
        return 295.1 + 0.00065 * (alt_m - 20000)
    return 303.0 + 0.0014 * min(alt_m - 32000, 15000)


def generate_flight_packets(dt: float = 0.5) -> list[DecodedPacket]:
    packets: list[DecodedPacket] = []
    t = 0.0
    alt = vz = vx = vy = x = y = 0.0
    seq = 0
    s2_fired = drogue_fired = main_fired = False
    az = math.radians(62.0)
    sin_az, cos_az = math.sin(az), math.cos(az)
    landed_frames = 0

    for _ in range(900):
        g = 9.80665 * (6371000.0 / (6371000.0 + alt)) ** 2
        rho = 1.225 * math.exp(-alt / 7200.0)
        speed = math.sqrt(vx * vx + vy * vy + vz * vz)

        if t < 2.0:
            state, az_g = 1, 0.0
        elif t < 6.5:
            state = 2
            thrust = 138.0 - 3.5 * (t - 2.0)
            drag = (0.5 * rho * speed * speed * 0.42 * 0.014) / 34.0
            vz += (thrust * 0.985 - drag - g) * dt
            vx += thrust * 0.145 * sin_az * dt
            vy += thrust * 0.145 * cos_az * dt
            az_g = (thrust - drag) / 9.80665
        elif t < 9.5:
            state = 3
            drag = (0.5 * rho * speed * speed * 0.35 * 0.012) / 20.0
            dz = drag * (vz / speed) if speed > 0 else 0.0
            dx = drag * (vx / speed) if speed > 0 else 0.0
            dy = drag * (vy / speed) if speed > 0 else 0.0
            vz += (-g - dz) * dt
            vx -= dx * dt
            vy -= dy * dt
            az_g = -dz / 9.80665
        elif t < 15.0:
            state = 4
            s2_fired = True
            thrust = 176.0 + 4.0 * (t - 9.5)
            drag = (0.5 * rho * speed * speed * 0.30 * 0.0085) / 14.0
            vz += (thrust * 0.975 - drag - g) * dt
            vx += thrust * 0.155 * sin_az * dt
            vy += thrust * 0.155 * cos_az * dt
            az_g = (thrust - drag) / 9.80665
        elif vz > 0 and not drogue_fired:
            state = 5
            drag = (0.5 * rho * speed * speed * 0.28 * 0.0085) / 10.5
            dz = drag * (vz / speed) if speed > 0 else 0.0
            dx = drag * (vx / speed) if speed > 0 else 0.0
            dy = drag * (vy / speed) if speed > 0 else 0.0
            vz += (-g - dz) * dt
            vx -= dx * dt
            vy -= dy * dt
            az_g = -dz / 9.80665
        elif not drogue_fired:
            state = 6
            drogue_fired = True
            vz, az_g = -1.5, 0.0
        elif alt > 500.0:
            state = 7
            v_term = -min(185.0, 28.0 / math.sqrt(max(rho / 1.225, 0.003)))
            vz += (v_term - vz) * min(1.0, 0.35 * dt)
            we = 26.0 if 9000 < alt < 17000 else 8.5
            wn = 10.0 if 9000 < alt < 17000 else 3.0
            vx += (we - vx) * 0.25 * dt
            vy += (wn - vy) * 0.25 * dt
            az_g = 1.0 + (v_term - vz) * 0.02
        elif alt > 0.5:
            state = 8
            main_fired = True
            vz += (-6.8 - vz) * min(1.0, 1.4 * dt)
            vx += (5.0 - vx) * 0.6 * dt
            vy += (2.0 - vy) * 0.6 * dt
            az_g = 1.0 + abs(-6.8 - vz) * 0.08
        else:
            state = 9
            alt = vz = vx = vy = 0.0
            az_g = 1.0
            landed_frames += 1

        alt = max(0.0, alt + vz * dt)
        x += vx * dt
        y += vy * dt
        mach = math.sqrt(vx * vx + vy * vy + vz * vz) / _speed_of_sound(alt)

        flags = 0
        if alt > 20000 or (0.75 <= mach <= 1.35):
            flags |= 1 << 0
        if s2_fired:
            flags |= 1 << 1
        if drogue_fired:
            flags |= 1 << 2
        if main_fired:
            flags |= 1 << 3

        vbat = max(7100, int(round(7840 - t * 0.85 - (35 if s2_fired else 0) - (25 if drogue_fired else 0) - (25 if main_fired else 0))))
        packets.append(
            DecodedPacket(
                seq=seq,
                mission_ms=int(round(t * 1000)),
                state=state,
                state_name=FLIGHT_STATE_NAMES[state],
                flags=flags,
                alt_m=alt,
                vel_z_mps=vz,
                accel_z_g=az_g,
                mach=mach,
                lat_deg=LAUNCH_LAT + y / METERS_PER_DEG_LAT,
                lon_deg=LAUNCH_LON + x / METERS_PER_DEG_LON,
                vbat_mv=vbat,
                rx_crc=0,
            )
        )
        seq += 1
        t += dt
        if landed_frames >= 6:
            break

    return packets


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate or stream BNEAT-TLM v1 binary packets")
    ap.add_argument("--out", type=Path, help="Write binary .tlm log file")
    ap.add_argument("--udp-host", default="127.0.0.1", help="Target UDP host")
    ap.add_argument("--udp-port", type=int, default=5005, help="Target UDP port")
    ap.add_argument("--stream", action="store_true", help="Stream packets over UDP")
    ap.add_argument("--speed", type=float, default=10.0, help="Replay speed multiplier")
    args = ap.parse_args()

    pkts = generate_flight_packets()
    if args.out:
        raw = b"".join(p.pack() for p in pkts)
        args.out.write_bytes(raw)
        print(f"Wrote {len(pkts)} BNEAT-TLM v1 frames ({len(raw)} bytes) to {args.out}")

    if args.stream:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        delay = max(0.01, 0.5 / max(0.1, args.speed))
        print(f"Streaming {len(pkts)} frames to udp://{args.udp_host}:{args.udp_port} at {args.speed}x...")
        for p in pkts:
            sock.sendto(p.pack(), (args.udp_host, args.udp_port))
            time.sleep(delay)
        sock.close()
        print("Stream complete.")


if __name__ == "__main__":
    main()
