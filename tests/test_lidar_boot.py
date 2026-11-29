import importlib.util
from pathlib import Path
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch


path = Path(__file__).resolve().parents[1] / "tools/field_services/wait_lidar_ready.py"
spec = importlib.util.spec_from_file_location("wait_lidar_ready", path)
lidar_boot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(lidar_boot)


class LidarBootTest(unittest.TestCase):
    def simulate(self, available, wall_offset, timeout):
        now = 0.
        def sleep(seconds):
            nonlocal now
            now += seconds

        clock = SimpleNamespace(monotonic=lambda: now, time=lambda: now + wall_offset(now), sleep=sleep)
        addr = Mock(side_effect=lambda _address: available(now))
        with patch.object(lidar_boot, "time", clock), patch.object(lidar_boot, "address_ready", addr):
            lidar_boot.wait_ready(["192.168.1.5"], earliest=1000, timeout=timeout)
        return now

    def test_waits_for_boot_clock_route_and_stable_time(self):
        elapsed = self.simulate(
            available=lambda now: now >= 5,
            wall_offset=lambda now: 0 if now < 3 else 1000 if now < 6 else 1200,
            timeout=15,
        )
        self.assertEqual(elapsed, 8)

    def test_missing_local_address_defers_lidar(self):
        with self.assertRaisesRegex(TimeoutError, "192.168.1.5"):
            self.simulate(lambda _: False, lambda _: 1000, timeout=3)
