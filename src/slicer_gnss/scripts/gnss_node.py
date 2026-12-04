#!/usr/bin/env python3
"""ROS1 live GNSS bridge. Uses wall-loop diagnostics even with paused ROS time."""
from collections import deque
from dataclasses import asdict
import math
import json
import os
from pathlib import Path
import queue
import time

import rospy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import String

from slicer_gnss.core import GnssModel
from slicer_gnss.heading import HeadingStream
from slicer_gnss.msg import Heading
from slicer_gnss.receiver_time import gga_utc_nanoseconds, gps_utc_nanoseconds, measurement_or_receipt
from slicer_gnss.sources import SerialSource, TcpSource
from slicer_gnss.unicore import parse_versiona
from slicer_gnss.upstream_ntrip import UpstreamNtripClient as NtripClient
from slicer_gnss.upstream_nmea import NmeaFixAdapter
from slicer_gnss.quality import apply_rtk_policy


class ReceiptQueue(queue.Queue):
    """Bind source host receipt to ROS time before processing can be delayed.

    LiveSource.emit captures _received_wall/_received_mono just before enqueue.
    Wall-clock ROS time uses that captured wall epoch directly. Under /clock,
    capture the ROS epoch here: a paused, scaled or reset simulation clock
    cannot be reconstructed later by subtracting host monotonic elapsed time.
    Measurement epochs are evaluated separately from this host receipt.
    """
    def put(self, event, block=True, timeout=None):
        event = dict(event)
        event["_received_ros"] = (rospy.Time.from_sec(event["_received_wall"])
                                  if rospy.rostime.is_wallclock() else rospy.Time.now())
        return super().put(event, block, timeout)


def text(value):
    if value is None:
        return "unknown"
    if isinstance(value, float):
        return "{:.3f}".format(value) if math.isfinite(value) else "unknown"
    if isinstance(value, bool):
        return "true" if value else "false"
    return str(value)


def positive_param(name, default):
    value = float(rospy.get_param(name, default))
    if not math.isfinite(value) or value <= 0:
        raise ValueError(name + " must be positive and finite")
    return value


def quality_message(snapshot, stamp, source):
    """Render one combined snapshot in the existing receiver diagnostic format.

    /gnss/fix_quality uses the associated NavSatFix's exact selected stamp. Raw
    GGA quality, UTC, session, validity and fresh_rtk_usable therefore describe
    that fix, even though standard GBAS_FIX represents both RTK fixed and float.
    The independent /gnss/diagnostics heartbeat retains its existing cadence.
    """
    status = DiagnosticStatus()
    status.name = "cup_gnss/receiver"
    status.hardware_id = source
    status.level = snapshot["level"]
    status.message = snapshot["message"]
    status.values = [KeyValue(key=key, value=text(value))
                     for key, value in snapshot["diagnostics"].items()]
    message = DiagnosticArray()
    message.header.stamp = stamp
    message.status = [status]
    return message


def main():
    rospy.init_node("cup_gnss")
    source_name = str(rospy.get_param("~source", "tcp"))
    model = GnssModel(
        source=source_name,
        data_timeout_s=positive_param("~data_timeout_s", 2.5),
        max_differential_age_s=positive_param("~max_differential_age_s", 5.0),
        max_source_age_s=positive_param("~max_source_age_s", 2.0),
        future_tolerance_s=float(rospy.get_param("~future_tolerance_s", 0.5)),
    )
    fix_adapter = NmeaFixAdapter()
    heading_stream = HeadingStream()
    ntrip_enabled = bool(rospy.get_param("~ntrip_enabled", False))
    um982_field_output = source_name == "serial" and bool(rospy.get_param("~um982_field_output", False))
    pause_file = str(rospy.get_param("~rtcm_pause_file", ""))
    gst_wait = positive_param("~gst_association_wait_s", 0.15)
    if gst_wait > 0.5 or gst_wait >= model.data_timeout_s:
        raise ValueError("GST association window must be at most 0.5 s and shorter than data timeout")
    if ntrip_enabled and source_name != "serial":
        raise ValueError("NTRIP requires the single-owner serial source")
    events = ReceiptQueue(maxsize=256)
    if source_name == "tcp":
        port = int(rospy.get_param("~tcp_port", 10110))
        if not 1 <= port <= 65535:
            raise ValueError("tcp_port outside 1..65535")
        worker = TcpSource(events, host=str(rospy.get_param("~tcp_host", "127.0.0.1")), port=port)
    elif source_name == "serial":
        port = str(rospy.get_param("~serial_port", "/dev/gnss"))
        baud = int(rospy.get_param("~baud", 115200))
        if baud <= 0:
            raise ValueError("baud must be positive")
        worker = SerialSource(events, port=port, baud=baud, pause_file=pause_file,
                              expected_serial=str(rospy.get_param("~expected_usb_serial", "")),
                              um982_gst=bool(rospy.get_param("~um982_gst", False)),
                              um982_field_output=um982_field_output)
        rospy.loginfo("Serial owner: 8N1, no flow control, DTR=RTS=false")
    else:
        raise ValueError("source must be tcp or serial; replay sources are not supported")
    ntrip = None
    evidence_files = []
    frame_callback = None
    evidence_dir = str(rospy.get_param("~rtcm_evidence_dir", ""))
    if ntrip_enabled and evidence_dir:
        directory = Path(evidence_dir)
        directory.mkdir(mode=0o700, parents=True, exist_ok=False)
        rx_stream = (directory / "received.rtcm3").open("xb", buffering=0)
        tx_stream = (directory / "serial-written.rtcm3").open("xb", buffering=0)
        frame_log = (directory / "frames.jsonl").open("x", buffering=1)
        evidence_files = [rx_stream, tx_stream, frame_log]

        def record_frame(event):
            frame = event["frame"]
            record = {key: value for key, value in event.items() if key != "frame"}
            record.update(wall_time_s=time.time(), length=len(frame))
            if event["direction"] == "rx":
                rx_stream.write(frame)
            elif event["accepted_count"]:
                tx_stream.write(frame[:event["accepted_count"]])
            frame_log.write(json.dumps(record, sort_keys=True) + "\n")
        frame_callback = record_frame
    if ntrip_enabled:
        ntrip = NtripClient(
            credentials_file=str(rospy.get_param("~ntrip_credentials_file", "/run/secrets/slicer_ntrip.json")),
            gga_provider=worker.get_gga, rtcm_writer=worker.write_rtcm,
            host=str(rospy.get_param("~ntrip_host", "rtk.ntrip.qxwz.com")),
            port=int(rospy.get_param("~ntrip_port", 8002)),
            mountpoint=str(rospy.get_param("~ntrip_mountpoint", "AUTO")),
            pause_file=pause_file, frame_callback=frame_callback)

    receiver_version = None

    def combined_snapshot(now=None):
        snapshot = apply_rtk_policy(
            model.snapshot(now), ntrip.snapshot() if ntrip else None,
            worker.rtcm_write_snapshot() if source_name == "serial" else None,
            max_age=model.max_differential_age_s)
        if um982_field_output:
            device_model, firmware = receiver_version or (None, None)
            snapshot["diagnostics"].update(receiver_model=device_model, receiver_firmware=firmware)
        return snapshot

    frame_id = str(rospy.get_param("~frame_id", "gnss_link"))
    nmea_pub = rospy.Publisher("/gnss/nmea", String, queue_size=100)
    fix_pub = rospy.Publisher("/gnss/fix", NavSatFix, queue_size=10)
    quality_pub = rospy.Publisher("/gnss/fix_quality", DiagnosticArray, queue_size=10)
    diag_pub = rospy.Publisher("/gnss/diagnostics", DiagnosticArray, queue_size=10)
    heading_pub = rospy.Publisher("/gnss/heading", Heading, queue_size=10)

    pending = deque(maxlen=128)

    def sample_stamp(received, measurement_ns):
        if not rospy.rostime.is_wallclock():
            return received, "receipt_ros_time"
        if not um982_field_output:
            return received, "receipt"
        stamp_ns, source = measurement_or_receipt(measurement_ns, received.to_nsec(), model.max_source_age_s)
        return rospy.Time(*divmod(stamp_ns, 1_000_000_000)), source

    def publish_heading(report, received):
        if report is not None:
            message = Heading(**asdict(report))
            measurement_ns = gps_utc_nanoseconds(report)
            message.header.stamp, message.stamp_source = sample_stamp(received, measurement_ns)
            message.received_stamp = received
            message.header.frame_id = frame_id
            heading_pub.publish(message)

    def publish_fix(snapshot, received, raw=None):
        if raw is not None and um982_field_output and rospy.rostime.is_wallclock():
            measurement_ns = gga_utc_nanoseconds(snapshot["diagnostics"]["gga_utc_time"], received.to_nsec())
        else:
            measurement_ns = None
        stamp, stamp_source = sample_stamp(received, measurement_ns)
        try:
            fix = fix_adapter.to_fix(raw, snapshot, stamp, frame_id)
        except ValueError:
            # A library/policy mismatch must never keep a valid cached fix.
            # The next real advancing GGA may recover; no raw library text leaks.
            model._reject("upstream_message_adaptation_failed")
            pending.clear()
            snapshot = combined_snapshot()
            fix = fix_adapter.to_fix(None, snapshot, received, frame_id)
            stamp_source = "receipt_invalid_fix"
        snapshot["diagnostics"].update(
            fix_stamp_source=stamp_source,
            fix_received_ros_ns=received.to_nsec(),
            gga_gst_measurement_utc_ns=measurement_ns,
        )
        fix_pub.publish(fix)
        quality_pub.publish(quality_message(snapshot, fix.header.stamp, source_name))

    def publish_pending(now):
        while pending:
            snapshot, stamp, received, raw = pending[0]
            diagnostics = snapshot["diagnostics"]
            if diagnostics["session"] != model.session:
                pending.popleft()
                continue
            gst = model.gst_at(diagnostics["gga_utc_time"], diagnostics["session"], received, gst_wait)
            if gst is None and now - received < gst_wait:
                break
            pending.popleft()
            errors = gst["receiver_error_fields"] if gst else {}
            diagnostics.update(
                receiver_gst_gga_match=gst is not None,
                receiver_uncertainty_source="same-session, same-epoch GST" if gst else "none",
                receiver_gst_utc_time=gst["utc_time"] if gst else "",
                receiver_gst_lon_std_m=errors.get("lon_std_dev"),
                receiver_gst_lat_std_m=errors.get("lat_std_dev"),
                receiver_gst_alt_std_m=errors.get("alt_std_dev"),
            )
            publish_fix(snapshot, stamp, raw)

    worker.start()
    if ntrip:
        ntrip.start()
    next_diagnostics = time.monotonic()
    try:
        while not rospy.is_shutdown():
            try:
                event = events.get(timeout=0.05)
            except queue.Empty:
                event = None
            if event is not None:
                stamp = event["_received_ros"]
                if event["kind"] == "heading":
                    if time.monotonic() - event["_received_mono"] <= model.max_source_age_s:
                        report = heading_stream.ingest(event["raw"], event["session"])
                        publish_heading(report, stamp)
                elif event["kind"] == "receiver_version":
                    version = parse_versiona(event["raw"])
                    if version is not None and version != receiver_version:
                        receiver_version = version
                        rospy.loginfo("GNSS receiver model=%s firmware=%s", *version)
                else:
                    if event["kind"] == "transport":
                        receiver_version = None
                        if not event["connected"]:
                            publish_heading(heading_stream.disconnect(), stamp)
                    result = model.ingest(event)
                    if result["raw"] is not None:
                        nmea_pub.publish(String(data=result["raw"]))
                    snapshot = combined_snapshot()
                    if result["publish_fix"] or (result["changed"] and not snapshot["fix"]["valid"]):
                        if snapshot["fix"]["valid"]:
                            pending.append((snapshot, stamp, event["_received_mono"], model.latest_gga_raw["raw"]))
                        else:
                            pending.clear()
                            publish_fix(snapshot, stamp)
            now = time.monotonic()
            publish_pending(now)
            if now >= next_diagnostics:
                snapshot = combined_snapshot(now)
                diag_pub.publish(quality_message(snapshot, rospy.Time.now(), source_name))
                # No valid-position republishing from a cache. Invalid heartbeat
                # prevents a previous valid fix appearing current after disconnect.
                if not snapshot["fix"]["valid"]:
                    pending.clear()
                    publish_fix(snapshot, rospy.Time.now())
                next_diagnostics = now + 1.0
    finally:
        if ntrip:
            ntrip.stop()
            ntrip.join(timeout=4.0)
        worker.stop()
        worker.join(timeout=3.0)
        for stream in evidence_files:
            stream.close()
        if worker.is_alive():
            rospy.logwarn("GNSS source thread did not stop before the 3-second shutdown deadline")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, TypeError) as exc:
        rospy.logfatal(str(exc))
        raise SystemExit(2)
