import random
import time
from datetime import datetime, timezone
import serial

# Limites approximatives couvrant l'ensemble d'Angers (en degrés décimaux)
ANGERS_LAT_MIN = 47.435
ANGERS_LAT_MAX = 47.515
ANGERS_LON_MIN = -0.610
ANGERS_LON_MAX = -0.495
ANGERS_ALT_MIN = 15.0
ANGERS_ALT_MAX = 75.0


def nmea_checksum(payload_without_dollar: str) -> str:
    """Calcule le checksum NMEA (XOR des octets entre '$' et '*')."""
    cs = 0
    for ch in payload_without_dollar:
        cs ^= ord(ch)
    return f"{cs:02X}"


def format_lat_lon(deg_val: float, is_lat: bool) -> tuple[str, str]:
    """Convertit des degrés décimaux en format NMEA (DDMM.MMMM ou DDDMM.MMMM) et hémisphère."""
    hemi = ("N" if deg_val >= 0 else "S") if is_lat else ("E" if deg_val >= 0 else "W")
    abs_deg = abs(deg_val)
    deg_int = int(abs_deg)
    minutes = (abs_deg - deg_int) * 60.0
    width = 2 if is_lat else 3
    coord_str = f"{deg_int:0{width}d}{minutes:07.4f}"
    return coord_str, hemi


def build_gngga(
    lat_deg: float,
    lon_deg: float,
    alt_m: float = 40.0,
    fix_quality: int = 4,
    num_sats: int = 18,
    hdop: float = 0.6,
    geoid_sep_m: float = 47.0,
    age_diff_sec: float = 1.0,
    station_id: str = "0001",
) -> str:
    """Construit une trame NMEA complète $GNGGA,...*HH\r\n (qualité 4 = RTK Fixed)."""
    now = datetime.now(timezone.utc)
    utc_time = now.strftime("%H%M%S.%f")[:9]  # HHMMSS.ss

    lat_str, lat_hemi = format_lat_lon(lat_deg, is_lat=True)
    lon_str, lon_hemi = format_lat_lon(lon_deg, is_lat=False)

    body = (
        f"GNGGA,{utc_time},{lat_str},{lat_hemi},"
        f"{lon_str},{lon_hemi},{fix_quality},{num_sats:02d},"
        f"{hdop:.1f},{alt_m:.1f},M,{geoid_sep_m:.1f},M,"
        f"{age_diff_sec:.1f},{station_id}"
    )
    checksum = nmea_checksum(body)
    return f"${body}*{checksum}\r\n"


def main() -> None:
    port = "/dev/serial0"
    baudrate = 115200
    interval_sec = 1.0  # 1 trame par seconde

    with serial.Serial(port=port, baudrate=baudrate, timeout=1.0) as ser:
        print(f"Envoi GNGGA aléatoire sur tout Angers (qualité 4) sur {port}...")
        print("Pour une boucle locale UART, reliez TX GPIO14 (broche 8) à RX GPIO15 (broche 10).")
        try:
            while True:
                lat = random.uniform(ANGERS_LAT_MIN, ANGERS_LAT_MAX)
                lon = random.uniform(ANGERS_LON_MIN, ANGERS_LON_MAX)
                alt = round(random.uniform(ANGERS_ALT_MIN, ANGERS_ALT_MAX), 1)
                sats = random.randint(14, 24)
                hdop = round(random.uniform(0.5, 0.9), 1)
                age_diff = round(random.uniform(0.5, 2.0), 1)

                sentence = build_gngga(
                    lat_deg=lat,
                    lon_deg=lon,
                    alt_m=alt,
                    fix_quality=4,
                    num_sats=sats,
                    hdop=hdop,
                    age_diff_sec=age_diff,
                    station_id="0001",
                )
                ser.write(sentence.encode("ascii"))
                print(f"{sentence.strip()}  [lat={lat:.5f}, lon={lon:.5f}]")
                time.sleep(interval_sec)
        except KeyboardInterrupt:
            print("\nArrêt de l'envoi.")


if __name__ == "__main__":
    main()