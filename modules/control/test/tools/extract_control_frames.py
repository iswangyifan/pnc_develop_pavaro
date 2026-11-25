#!/usr/bin/env python3
"""Cut control input messages out of an ebag into a replay record file.

Usage:
  extract_control_frames.py <bag.ebag> --start <sec|HH:MM:SS[.f]>
                            --duration <sec> -o <out.rec.gz>

Output format is compatible with Planning ReplayRecord:
  magic "PLNREC1\\n", u64 start_ns, u64 end_ns, u32 count,
  count x { u16 topic_len, topic, u64 t_ns, u32 size, payload }

High-rate topics are thinned to the last message before each 100 ms tick.
"""

import argparse
import datetime
import gzip
import struct


CONTROL_TOPICS = (
    "/pnc/planning",
    "/localization/output",
    "/data_interface/chassis/chassis_info",
    "/data_interface/chassis/vehicle_body",
    "/perception/em/inner/lidar_trailer_detection",
    "/pnc/safety_control",
    "/pnc/safety_guardian",
)
THIN_TOPICS = (
    "/localization/output",
    "/data_interface/chassis/chassis_info",
    "/data_interface/chassis/vehicle_body",
)
TICK_NS = 100_000_000
MAGIC = b"PLNREC1\n"


class BagReader:
    def __init__(self, path):
        self.f = open(path, "rb")
        if not self.f.read(13).startswith(b"#ROSBAG V2"):
            raise ValueError("not a rosbag v2 file: " + path)

    @staticmethod
    def _fields(header):
        fields = {}
        i = 0
        while i < len(header):
            (n,) = struct.unpack_from("<I", header, i)
            key, value = header[i + 4:i + 4 + n].split(b"=", 1)
            fields[key] = value
            i += 4 + n
        return fields

    def _records(self, buf):
        i = 0
        while i + 4 <= len(buf):
            (hl,) = struct.unpack_from("<I", buf, i)
            header = self._fields(buf[i + 4:i + 4 + hl])
            (dl,) = struct.unpack_from("<I", buf, i + 4 + hl)
            start = i + 8 + hl
            yield header, buf[start:start + dl]
            i = start + dl

    def messages(self):
        conns = {}
        while True:
            raw = self.f.read(4)
            if len(raw) < 4:
                return
            (hl,) = struct.unpack("<I", raw)
            header = self._fields(self.f.read(hl))
            (dl,) = struct.unpack("<I", self.f.read(4))
            op = header[b"op"]
            if op != b"\x05":
                if op == b"\x07":
                    topic = header[b"topic"].decode()
                    conns[header[b"conn"]] = topic
                self.f.seek(dl, 1)
                continue
            if header.get(b"compression", b"none") != b"none":
                raise ValueError("compressed chunk not supported")
            for record_header, data in self._records(self.f.read(dl)):
                if record_header[b"op"] == b"\x07":
                    topic = record_header[b"topic"].decode()
                    conns[record_header[b"conn"]] = topic
                elif record_header[b"op"] == b"\x02":
                    sec, nsec = struct.unpack("<II", record_header[b"time"])
                    yield conns.get(record_header[b"conn"], ""), (
                        sec * 1_000_000_000 + nsec
                    ), data


def bag_start_ns(path):
    for _, timestamp_ns, _ in BagReader(path).messages():
        return timestamp_ns
    raise ValueError("empty bag")


def parse_start(text, path):
    begin = bag_start_ns(path)
    if ":" not in text:
        return begin + int(float(text) * 1e9)
    tz = datetime.timezone(datetime.timedelta(hours=8))
    day = datetime.datetime.fromtimestamp(begin / 1e9, tz)
    hms = datetime.datetime.strptime(
        text, "%H:%M:%S.%f" if "." in text else "%H:%M:%S"
    )
    at = day.replace(
        hour=hms.hour,
        minute=hms.minute,
        second=hms.second,
        microsecond=hms.microsecond,
    )
    return int(at.timestamp() * 1e9)


def extract(path, start_ns, end_ns):
    initial = {}
    window = []
    reader = BagReader(path)
    for topic, timestamp_ns, payload in reader.messages():
        if topic not in CONTROL_TOPICS:
            continue
        if timestamp_ns < start_ns:
            initial[topic] = (topic, timestamp_ns, payload)
        elif timestamp_ns <= end_ns:
            window.append((topic, timestamp_ns, payload))

    last_in_tick = {}
    kept = []
    for message in window:
        topic, timestamp_ns, _ = message
        if topic in THIN_TOPICS:
            tick = (timestamp_ns - start_ns) // TICK_NS
            last_in_tick[(topic, tick)] = message
        else:
            kept.append(message)
    kept.extend(last_in_tick.values())
    records = sorted(
        list(initial.values()) + kept,
        key=lambda message: message[1],
    )
    return records


def write(output, start_ns, end_ns, records):
    opener = gzip.open if output.endswith(".gz") else open
    with opener(output, "wb") as stream:
        stream.write(MAGIC)
        stream.write(struct.pack("<QQI", start_ns, end_ns, len(records)))
        for topic, timestamp_ns, payload in records:
            name = topic.encode()
            stream.write(struct.pack("<H", len(name)) + name)
            stream.write(struct.pack("<QI", timestamp_ns, len(payload)))
            stream.write(payload)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("bag")
    parser.add_argument("--start", required=True)
    parser.add_argument("--duration", type=float, required=True)
    parser.add_argument("-o", "--out", required=True)
    args = parser.parse_args()

    start_ns = parse_start(args.start, args.bag)
    end_ns = start_ns + int(args.duration * 1e9)
    records = extract(args.bag, start_ns, end_ns)
    write(args.out, start_ns, end_ns, records)

    counts = {}
    for topic, _, payload in records:
        count, size = counts.get(topic, (0, 0))
        counts[topic] = (count + 1, size + len(payload))
    for topic in sorted(counts):
        count, size = counts[topic]
        print("%-48s %5d msgs %8.1f KB" % (
            topic, count, size / 1024
        ))


if __name__ == "__main__":
    main()
