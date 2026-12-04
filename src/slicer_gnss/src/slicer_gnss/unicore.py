"""ASCII log framing common to Unicore N4 receiver messages."""

import csv
import re
import zlib


UNIHEADING_PREFIX = "#UNIHEADINGA,"
VERSION_PREFIX = "#VERSIONA,"


def ascii_fields(raw, prefix):
    if not raw.startswith(prefix) or not raw.isascii():
        return None
    packet, _, checksum = raw.partition("*")
    if not re.fullmatch(r"[0-9a-fA-F]{8}", checksum):
        return None
    # N4 uses reflected CRC-32 with initial and final XOR both zero. The
    # ASCII sync marker '#' and delimiter '*' sit outside the checksum.
    crc = zlib.crc32(packet[1:].encode("ascii"), 0xFFFFFFFF) ^ 0xFFFFFFFF
    if crc != int(checksum, 16):
        return None
    header, separator, data = packet.partition(";")
    return (header.split(","), data) if separator else None


def parse_versiona(raw):
    """Return model and firmware from a CRC-verified VERSIONA response."""
    record = ascii_fields(raw, VERSION_PREFIX)
    if record is None:
        return None
    try:
        fields = next(csv.reader([record[1]], strict=True))
    except csv.Error:
        return None
    if len(fields) >= 2 and all(value and value.isprintable() for value in fields[:2]):
        return fields[0], fields[1]
    return None
