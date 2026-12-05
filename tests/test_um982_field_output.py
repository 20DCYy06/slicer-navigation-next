from datetime import datetime, timezone
from functools import reduce
from operator import xor
import os
import pathlib
import pty
import queue
import select
import sys
import time
import tty
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src/slicer_gnss/src"))

from slicer_gnss.ntrip import crc24q
from slicer_gnss.sources import SerialSource
from test_um982_heading import FIXED


@unittest.skipUnless(os.name == "posix", "pseudo-serial integration requires POSIX")
class Um982FieldOutputTest(unittest.TestCase):
    def test_one_serial_owner_applies_field_output_on_the_open_port(self):
        master_fd, slave_fd = pty.openpty()
        self.addCleanup(os.close, master_fd)
        self.addCleanup(os.close, slave_fd)
        tty.setraw(slave_fd)
        source = SerialSource(queue.Queue(), os.ttyname(slave_fd),
                              um982_gst=True, um982_field_output=True)
        expected = (b"UNLOG GPGLL\r\nUNLOG GPVTG\r\nUNLOG GPTHS\r\n"
                    b"GPGGA 0.1\r\nGPGST 0.1\r\nUNIHEADINGA 0.1\r\n"
                    b"GPGSA 1\r\nGPGSV 1\r\nGPRMC 1\r\nVERSIONA\r\n")
        source.start()
        self.addCleanup(source.join, 2.0)
        self.addCleanup(source.stop)
        event = source.events.get(timeout=2.0)
        self.assertTrue(event.get("connected"), event)
        received = bytearray()
        deadline = time.monotonic() + 2.0
        while len(received) < len(expected):
            ready, _, _ = select.select([master_fd], [], [], max(0, deadline - time.monotonic()))
            if not ready:
                break
            received.extend(os.read(master_fd, 1024))
        self.assertEqual(received, expected)
        self.assertFalse(select.select([master_fd], [], [], 0.1)[0])

        # 10 Hz reception continues to feed the unchanged GGA-gated RTCM path.
        os.write(master_fd, b"$command,GPGGA 0.1,response: OK*30\r\n")
        for offset in (0.2, 0.1):
            instant = datetime.fromtimestamp(time.time() - offset, tz=timezone.utc)
            utc = instant.strftime("%H%M%S.%f")[:8]
            payload = f"GNGGA,{utc},4500.000,N,12300.000,W,4,18,0.6,32.0,M,0.0,M,0.3,0001"
            checksum = reduce(xor, payload.encode("ascii"), 0)
            os.write(master_fd, f"${payload}*{checksum:02X}\r\n".encode("ascii"))
        self.assertEqual(source.events.get(timeout=2.0)["kind"], "status")
        for _ in range(2):
            event = source.events.get(timeout=2.0)
            self.assertEqual(event["kind"], "nmea")
            self.assertTrue(event["nmea"].startswith("$GNGGA,"), event["nmea"])
        body = b"\xd3\x00\x03\x3e\xd0\x00"
        packet = body + crc24q(body).to_bytes(3, "big")
        self.assertEqual(source.write_rtcm(packet), len(packet))
        self.assertTrue(select.select([master_fd], [], [], 1.0)[0])
        self.assertEqual(os.read(master_fd, len(packet)), packet)


class ReceiverTimingTest(unittest.TestCase):
    def test_gga_utc_resolves_across_midnight(self):
        from slicer_gnss.receiver_time import gga_utc_nanoseconds

        receipt = 1_796_342_400_010_000_000  # 2026-12-04 00:00:00.010 UTC
        self.assertEqual(gga_utc_nanoseconds("235959.900", receipt), receipt - 110_000_000)
        self.assertEqual(gga_utc_nanoseconds("000000.000", receipt), receipt - 10_000_000)
        self.assertIsNone(gga_utc_nanoseconds("246000.00", receipt))

    def test_gga_and_heading_have_same_epoch_even_in_a_serial_burst(self):
        from slicer_gnss.heading import parse_uniheadinga
        from slicer_gnss.receiver_time import gga_utc_nanoseconds, gps_utc_nanoseconds

        receipt = 1_788_048_092_300_000_000
        report = parse_uniheadinga(FIXED)
        self.assertEqual(report.receiver_output_delay_ms, 12)
        self.assertEqual(gps_utc_nanoseconds(report), 1_788_048_092_200_000_000)
        self.assertEqual(gga_utc_nanoseconds("000132.2", receipt), gps_utc_nanoseconds(report))

    def test_derived_epoch_is_used_only_for_a_plausible_live_measurement(self):
        from slicer_gnss.receiver_time import measurement_or_receipt

        receipt = 1_796_342_400_010_000_000
        self.assertEqual(measurement_or_receipt(receipt - 80_000_000, receipt, 2.0),
                         (receipt - 80_000_000, "receiver_utc"))
        self.assertEqual(measurement_or_receipt(receipt - 2_001_000_000, receipt, 2.0),
                         (receipt, "receipt_stale_receiver_utc"))
        self.assertEqual(measurement_or_receipt(receipt + 1_000_000, receipt, 2.0),
                         (receipt, "receipt_future_receiver_utc"))
        self.assertEqual(measurement_or_receipt(None, receipt, 2.0),
                         (receipt, "receipt_no_receiver_utc"))

    def test_version_diagnostic_reads_model_and_firmware(self):
        from slicer_gnss.unicore import parse_versiona

        raw = ('#VERSIONA,79,GPS,FINE,2326,378237000,15434,0,18,889;"UM982",'
               '"R4.10Build15434","HRPT00-S10C-P","2310415000012-LR23A2225208904",'
               '"ff2740966a10124c","2024/08/08"*769fd54f')
        self.assertEqual(parse_versiona(raw), ("UM982", "R4.10Build15434"))
        self.assertIsNone(parse_versiona(raw.replace("UM982", "UM980")))


if __name__ == "__main__":
    unittest.main()
