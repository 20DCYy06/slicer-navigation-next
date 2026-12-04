import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "src/slicer_gnss/src"))

from slicer_gnss.heading import HeadingStream, parse_uniheadinga
from slicer_gnss.sources import LineFramer


# Unicore N4 §7.3.48 example, joined into its original wire format.
NO_SOLUTION = (
    '#UNIHEADINGA,97,GPS,FINE,2190,365174000,0,0,18,12;INSUFFICIENT_OBS,NONE,'
    '0.0000,0.0000,0.0000,0.0000,0.0000,0.0000,"",0,0,0,0,0,00,0,0*ee072604'
)
PAYLOAD = '0.3860,359.9,-2.0,0.0000,0.3400,0.4500,"",28,19,19,17,0,00,0,0'
FIXED = '#UNIHEADINGA,97,GPS,FINE,2434,110200,0,0,18,12;SOL_COMPUTED,NARROW_INT,' + PAYLOAD + '*3d3f777c'
LOST = '#UNIHEADINGA,97,GPS,FINE,2434,110400,0,0,18,12;INSUFFICIENT_OBS,NONE,' + PAYLOAD + '*2f0ef4aa'
RECOVERED = (
    '#UNIHEADINGA,97,GPS,FINE,2434,110600,0,0,18,12;SOL_COMPUTED,NARROW_INT,'
    + PAYLOAD.replace('359.9', '0.1') + '*a9db86bf'
)


class HeadingTest(unittest.TestCase):
    def test_serial_framer_retains_interleaved_gga_and_fragmented_heading(self):
        framer = LineFramer()
        gga = b"$GNGGA,130001.2,4500.000,N,12300.000,W,4,18,0.6,32.0,M,0.0,M,0.3,0001*40"
        line = FIXED.encode("ascii")
        self.assertEqual(framer.feed(gga + b"\r\n" + line[:39]), [gga.decode("ascii")])
        self.assertEqual(framer.feed(line[39:] + b"\r\n#VERSIONA,3\r\n"), [FIXED, "#VERSIONA,3"])

    def test_vendor_crc_and_invalid_solution(self):
        report = parse_uniheadinga(NO_SOLUTION)
        self.assertFalse(report.usable)
        self.assertEqual(report.solution_status, "INSUFFICIENT_OBS")
        self.assertEqual(report.heading_type, "NONE")
        self.assertEqual(report.baseline_m, 0.0)
        self.assertEqual((report.week, report.milliseconds_of_week), (2190, 365174000))

        corrupted = FIXED.replace('359.9', '359.8')
        self.assertIsNone(parse_uniheadinga(corrupted))
        self.assertIsNone(parse_uniheadinga(FIXED[:-1]))

    def test_fixed_solution_reports_raw_angles_baseline_sigma_and_epoch(self):
        report = parse_uniheadinga(FIXED)
        self.assertTrue(report.usable)
        self.assertEqual((report.time_system, report.time_status), ("GPS", "FINE"))
        self.assertEqual((report.week, report.milliseconds_of_week), (2434, 110200))
        self.assertEqual((report.solution_status, report.heading_type), ("SOL_COMPUTED", "NARROW_INT"))
        self.assertEqual((report.baseline_m, report.heading_deg, report.pitch_deg), (0.386, 359.9, -2.0))
        self.assertEqual((report.heading_std_deg, report.pitch_std_deg), (0.34, 0.45))
        north = FIXED.replace('359.9', '360').replace('*3d3f777c', '*4214c58d')
        self.assertEqual(parse_uniheadinga(north).heading_deg, 360.0)

    def test_float_unknown_time_or_missing_uncertainty_is_unusable(self):
        for raw in (
            FIXED.replace("NARROW_INT", "NARROW_FLOAT").replace("*3d3f777c", "*dca8dcf2"),
            FIXED.replace("FINE", "UNKNOWN").replace("*3d3f777c", "*68d6e273"),
            FIXED.replace("0.3400", "0").replace("*3d3f777c", "*1fa7d4b1"),
        ):
            with self.subTest(raw=raw):
                self.assertFalse(parse_uniheadinga(raw).usable)

    def test_loss_and_recovery_without_reusing_duplicate_or_older_epochs(self):
        stream = HeadingStream()
        self.assertTrue(stream.ingest(FIXED, "rx-1").usable)
        self.assertFalse(stream.ingest(LOST, "rx-1").usable)
        self.assertIsNone(stream.ingest(FIXED, "rx-1"))
        report = stream.ingest(RECOVERED, "rx-1")
        self.assertTrue(report.usable)
        self.assertEqual(report.heading_deg, 0.1)
        self.assertIsNone(stream.ingest(RECOVERED, "rx-1"))
        self.assertIsNone(stream.ingest(LOST, "rx-1"))
        disconnected = stream.disconnect()
        self.assertFalse(disconnected.usable)
        self.assertEqual(disconnected.source_session, "rx-1")
        self.assertIsNone(stream.disconnect())
        self.assertTrue(stream.ingest(FIXED, "rx-2").usable)

    def test_epoch_advances_at_week_boundary(self):
        stream = HeadingStream()
        last = FIXED.replace("2434,110200", "2433,604799800").replace("*3d3f777c", "*560be8b3")
        first = FIXED.replace("2434,110200", "2434,0").replace("*3d3f777c", "*0180c52e")
        self.assertTrue(stream.ingest(last, "rx-1").usable)
        self.assertTrue(stream.ingest(first, "rx-1").usable)


if __name__ == "__main__":
    unittest.main()
