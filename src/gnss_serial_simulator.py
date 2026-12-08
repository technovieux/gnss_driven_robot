#!/usr/bin/env python3
"""Simulate a GNSS receiver over a Linux serial port."""

import argparse
import datetime
import math
import os
import random
import select
import sys
import time


def nmea_checksum(payload):
    checksum = 0
    for character in payload:
        checksum ^= ord(character)
    return "{:02X}".format(checksum)


def to_nmea_coordinate(value, degree_width):
    degrees = int(abs(value))
    minute_units = int(round((abs(value) - degrees) * 60 * 10000))
    if minute_units >= 600000:
        degrees += 1
        minute_units = 0
    minute_whole, minute_fraction = divmod(minute_units, 10000)
    return "{:0{}d}{:02d}.{:04d}".format(
        degrees, degree_width, minute_whole, minute_fraction
    )


def random_position(center_lat, center_lon, radius_m, rng=None):
    rng = rng or random
    angle = rng.uniform(0, 2 * math.pi)
    distance = radius_m * math.sqrt(rng.random())
    north_m = distance * math.cos(angle)
    east_m = distance * math.sin(angle)
    latitude = center_lat + north_m / 111320.0
    longitude_scale = 111320.0 * max(abs(math.cos(math.radians(center_lat))), 1e-6)
    longitude = center_lon + east_m / longitude_scale
    latitude = max(-90.0, min(90.0, latitude))
    longitude = (longitude + 180.0) % 360.0 - 180.0
    return latitude, longitude


def build_gngga(latitude, longitude, rng=None):
    rng = rng or random
    now = datetime.datetime.utcnow().strftime("%H%M%S.%f")[:-4]
    lat = to_nmea_coordinate(latitude, 2)
    lon = to_nmea_coordinate(longitude, 3)
    lat_hemisphere = "N" if latitude >= 0 else "S"
    lon_hemisphere = "E" if longitude >= 0 else "W"
    quality = rng.choice((4, 5))
    satellites = rng.randint(12, 24)
    hdop = rng.uniform(0.6, 1.5)
    altitude = rng.uniform(20.0, 40.0)
    payload = (
        "GNGGA,{},{},{},{},{},{},{},{:.1f},{:.1f},M,46.9,M,,"
    ).format(
        now,
        lat,
        lat_hemisphere,
        lon,
        lon_hemisphere,
        quality,
        satellites,
        hdop,
        altitude,
    )
    return "${}*{}\r\n".format(payload, nmea_checksum(payload))


def open_serial(port):
    import termios

    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        original = termios.tcgetattr(fd)
        settings = termios.tcgetattr(fd)
        settings[0] = 0
        settings[1] = 0
        settings[2] = termios.CS8 | termios.CLOCAL | termios.CREAD
        settings[3] = 0
        settings[4] = termios.B115200
        settings[5] = termios.B115200
        settings[6][termios.VMIN] = 0
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, settings)
        return fd, original
    except OSError:
        os.close(fd)
        raise


def write_all(fd, data):
    remaining = memoryview(data)
    while remaining:
        try:
            written = os.write(fd, remaining)
            if written == 0:
                raise OSError("aucun octet écrit sur le port série")
            remaining = remaining[written:]
        except BlockingIOError:
            select.select([], [fd], [], 1.0)


def receive_lines(fd, buffer):
    try:
        data = os.read(fd, 4096)
    except BlockingIOError:
        return buffer
    if not data:
        return buffer

    buffer.extend(data)
    while b"\n" in buffer:
        raw_line, _, remainder = buffer.partition(b"\n")
        buffer = bytearray(remainder)
        line = raw_line.rstrip(b"\r").decode("ascii", errors="replace")
        if line:
            is_gga = line.startswith("$GNGGA") or line.startswith("$GPGGA")
            label = "UART-RX-GGA" if is_gga else "UART-RX"
            print("[{}] {}".format(label, line), flush=True)

    if len(buffer) > 4096:
        print("[UART] Ligne reçue trop longue, ignorée.", file=sys.stderr, flush=True)
        return bytearray()
    return buffer


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--port", default="/dev/ttyUSB0", help="port série du simulateur (défaut: /dev/ttyUSB0)"
    )
    parser.add_argument(
        "--interval", type=float, default=1.0, help="intervalle d'envoi en secondes (défaut: 1)"
    )
    parser.add_argument(
        "--lat", type=float, default=48.8566, help="latitude centrale (défaut: 48.8566)"
    )
    parser.add_argument(
        "--lon", type=float, default=2.3522, help="longitude centrale (défaut: 2.3522)"
    )
    parser.add_argument(
        "--radius", type=float, default=5.0, help="rayon aléatoire en mètres (défaut: 5)"
    )
    args = parser.parse_args()
    if not math.isfinite(args.interval) or args.interval <= 0:
        parser.error("--interval doit être supérieur à zéro")
    if not math.isfinite(args.radius) or args.radius < 0:
        parser.error("--radius ne peut pas être négatif")
    if not math.isfinite(args.lat) or not -90 <= args.lat <= 90:
        parser.error("--lat doit être comprise entre -90 et 90")
    if not math.isfinite(args.lon) or not -180 <= args.lon <= 180:
        parser.error("--lon doit être comprise entre -180 et 180")
    return args


def main():
    args = parse_args()
    try:
        fd, original_settings = open_serial(args.port)
    except (OSError, ImportError) as error:
        print("[UART] Impossible d'ouvrir {}: {}".format(args.port, error), file=sys.stderr)
        return 1

    print(
        "[UART] Simulation GNGGA sur {} (115200 8N1), Ctrl+C pour arrêter.".format(args.port),
        flush=True,
    )
    buffer = bytearray()
    next_send = time.monotonic()
    try:
        while True:
            timeout = max(0.0, min(0.1, next_send - time.monotonic()))
            readable, _, _ = select.select([fd], [], [], timeout)
            if readable:
                buffer = receive_lines(fd, buffer)

            now = time.monotonic()
            if now >= next_send:
                latitude, longitude = random_position(args.lat, args.lon, args.radius)
                frame = build_gngga(latitude, longitude)
                write_all(fd, frame.encode("ascii"))
                print("[UART-TX-GGA] {}".format(frame.rstrip()), flush=True)
                next_send = now + args.interval
    except KeyboardInterrupt:
        print("\n[UART] Simulation arrêtée.", flush=True)
    except OSError as error:
        print("[UART] Erreur de communication série: {}".format(error), file=sys.stderr)
        return 1
    finally:
        import termios

        try:
            termios.tcsetattr(fd, termios.TCSANOW, original_settings)
        finally:
            os.close(fd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
