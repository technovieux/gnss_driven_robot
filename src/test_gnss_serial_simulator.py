import math
import random
import re
import unittest

from gnss_serial_simulator import (
    build_gngga,
    nmea_checksum,
    random_position,
    to_nmea_coordinate,
)


class GnssSerialSimulatorTests(unittest.TestCase):
    def test_gngga_frame_has_valid_checksum_and_rtk_quality(self):
        frame = build_gngga(48.8566, 2.3522, random.Random(1)).strip()
        payload, checksum = frame[1:].split("*")

        self.assertEqual(checksum, nmea_checksum(payload))
        fields = payload.split(",")
        self.assertEqual(fields[0], "GNGGA")
        self.assertIn(fields[6], ("4", "5"))
        self.assertEqual(fields[3], "N")
        self.assertEqual(fields[5], "E")
        self.assertRegex(fields[2], re.compile(r"^\d{4}\.\d{4}$"))
        self.assertRegex(fields[4], re.compile(r"^\d{5}\.\d{4}$"))

    def test_zero_coordinate_uses_two_minute_digits(self):
        self.assertEqual(to_nmea_coordinate(0, 2), "0000.0000")
        self.assertEqual(to_nmea_coordinate(0, 3), "00000.0000")

    def test_random_positions_stay_within_the_requested_radius(self):
        center_lat, center_lon = 48.8566, 2.3522
        radius_m = 8.0
        rng = random.Random(2)

        for _ in range(100):
            latitude, longitude = random_position(center_lat, center_lon, radius_m, rng)
            north_m = (latitude - center_lat) * 111320.0
            east_m = (longitude - center_lon) * 111320.0 * math.cos(math.radians(center_lat))
            self.assertLessEqual(math.hypot(north_m, east_m), radius_m + 0.01)


if __name__ == "__main__":
    unittest.main()
