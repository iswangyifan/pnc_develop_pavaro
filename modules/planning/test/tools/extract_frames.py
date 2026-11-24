#!/usr/bin/env python3
"""Cut planning input messages out of an ebag into a replay record file.

Usage:
  extract_frames.py <bag.ebag> --start <sec|HH:MM:SS[.f]> --duration <sec> -o <out.rec.gz>

--start is either seconds from bag start or Beijing wall time of day.
Output is gzip-compressed when the name ends with .gz. Format (little endian),
sorted by time:
  magic "PLNREC1\\n", u64 start_ns, u64 end_ns, u32 count,
  count x { u16 topic_len, topic, u64 t_ns, u32 size, payload }
The last message of every topic before start is kept as initial state.
Topics above 20 Hz are thinned to the last message before each 100 ms tick.
/pnc/control and /pnc/safety_guardian are slimmed to the fields planning reads
(needs python protobuf; run without -I if it lives in the user site).
"""

import argparse
import datetime
import gzip
import struct
import sys

# Topics planning_node subscribes to on the master board.
PLANNING_TOPICS = (
    "/perception/em/prediction",
    "/perception/em/inner/lidar_trailer_detection",
    "/perception/em/lanes",
    "/localization/output",
    "/v2v/localization/output",
    "/data_interface/chassis/chassis_info",
    "/data_interface/chassis/vehicle_body",
    "/pnc/panel_cmd",
    "/map/routing",
    "/perception/nn/tlr",
    "/perception/em/predictionleadervehicle",
    "/psc/state_output",
    "/pnc/control",
    "/pnc/safety_control",
    "/pnc/safety_guardian",
    "/perception/nn/tan",
)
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
    "/v2v/localization/output",
    "/data_interface/chassis/chassis_info",
    "/data_interface/chassis/vehicle_body",
    "/pnc/control",
)
# topic -> {sub-message: "all" | "scalars"}; "" is the top level.
SLIM_FIELDS = {
    "/pnc/control": {"": "scalars", "common_header": "all"},  # ControlConversion
    "/pnc/safety_guardian": {"common_header": "all", "control": "scalars"},
    "/pnc/planning": {
        "": "scalars",
        "common_header": "all",
        "estop": "all",
        "vehicle_body_control": "all",
        "scenario_status": "all",
        "platooning_status": "all",
        "trajectory_point": "all",
    },
}
TICK_NS = 100_000_000
MAGIC = b"PLNREC1\n"


class BagReader:
    """Minimal rosbag 2.x reader for uncompressed ebag chunks."""

    def __init__(self, path):
        self.f = open(path, "rb")
        if not self.f.read(13).startswith(b"#ROSBAG V2"):
            raise ValueError("not a rosbag v2 file: " + path)

    @staticmethod
    def _fields(header):
        fields, i = {}, 0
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
        """Yield (topic, t_ns, payload) in file order."""
        conns = {}
        self.defs = {}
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
                    self._add_conn(conns, header)
                self.f.seek(dl, 1)
                continue
            if header.get(b"compression", b"none") != b"none":
                raise ValueError("compressed chunk not supported")
            for h, data in self._records(self.f.read(dl)):
                if h[b"op"] == b"\x07":
                    self._add_conn(conns, h)
                elif h[b"op"] == b"\x02":
                    sec, nsec = struct.unpack("<II", h[b"time"])
                    yield conns.get(h[b"conn"], ""), sec * 1_000_000_000 + nsec, data


    def _add_conn(self, conns, header):
        topic = header[b"topic"].decode()
        conns[header[b"conn"]] = topic
        if b"def" in header:
            self.defs[topic] = (header[b"type"].decode(), header[b"def"])


class Slimmer:
    """Drops fields planning never reads, using the descriptor stored in the bag."""

    def __init__(self, defs):
        from google.protobuf import descriptor_pb2, descriptor_pool, message_factory
        self.classes = {}
        for topic in SLIM_FIELDS:
            if topic not in defs:
                continue
            type_name, raw = defs[topic]
            pool = descriptor_pool.DescriptorPool()
            pending = self._files(raw, descriptor_pb2)
            while pending:  # add in dependency order
                rest = [fd for fd in pending if not self._try_add(pool, fd)]
                if len(rest) == len(pending):
                    raise ValueError("unresolved proto deps for " + topic)
                pending = rest
            self.classes[topic] = message_factory.GetMessageClass(
                pool.FindMessageTypeByName(type_name))

    @staticmethod
    def _files(raw, descriptor_pb2):
        """ebag def: field 1 = FileDescriptorProto, field 2 = FileDescriptorSet."""
        files, i = {}, 0
        while i < len(raw):
            key, i = Slimmer._varint(raw, i)
            size, i = Slimmer._varint(raw, i)
            chunk = raw[i:i + size]
            i += size
            if key >> 3 == 1:
                fds = [descriptor_pb2.FileDescriptorProto.FromString(chunk)]
            else:
                fds = descriptor_pb2.FileDescriptorSet.FromString(chunk).file
            for fd in fds:
                files[fd.name] = fd
        return list(files.values())

    @staticmethod
    def _varint(buf, i):
        value = shift = 0
        while True:
            byte = buf[i]
            i += 1
            value |= (byte & 0x7F) << shift
            shift += 7
            if byte < 0x80:
                return value, i

    @staticmethod
    def _try_add(pool, fd):
        try:
            pool.Add(fd)
            return True
        except Exception:  # missing dependency, retry later
            return False

    @staticmethod
    def _copy_scalars(src, dst):
        for field, value in src.ListFields():
            if field.message_type is None and not Slimmer._repeated(field):
                setattr(dst, field.name, value)

    @staticmethod
    def _repeated(field):
        if hasattr(field, "is_repeated"):  # protobuf >= 5
            return field.is_repeated
        return field.label == field.LABEL_REPEATED

    def slim(self, topic, data):
        cls = self.classes.get(topic)
        if cls is None:
            return data
        src, dst = cls.FromString(data), cls()
        for sub, mode in SLIM_FIELDS[topic].items():
            if sub and sub not in src.DESCRIPTOR.fields_by_name:
                continue
            s = getattr(src, sub) if sub else src
            d = getattr(dst, sub) if sub else dst
            sub_field = src.DESCRIPTOR.fields_by_name.get(sub) if sub else None
            is_repeated = False
            if sub_field is not None:
                if hasattr(sub_field, "is_repeated"):
                    is_repeated = sub_field.is_repeated
                else:
                    is_repeated = sub_field.label == sub_field.LABEL_REPEATED
            if is_repeated:
                if mode == "all":
                    d = getattr(dst, sub)
                    for item in s:
                        d.add().CopyFrom(item)
                continue
            if sub_field is not None and sub_field.message_type is not None and not src.HasField(sub):
                continue
            if mode == "all":
                d.CopyFrom(s)
            else:
                self._copy_scalars(s, d)
        return dst.SerializeToString()


def bag_start_ns(path):
    for _, t, _ in BagReader(path).messages():
        return t
    raise ValueError("empty bag")


def parse_start(text, path):
    begin = bag_start_ns(path)
    if ":" not in text:
        return begin + int(float(text) * 1e9)
    tz = datetime.timezone(datetime.timedelta(hours=8))
    day = datetime.datetime.fromtimestamp(begin / 1e9, tz)
    hms = datetime.datetime.strptime(text, "%H:%M:%S.%f" if "." in text else "%H:%M:%S")
    at = day.replace(hour=hms.hour, minute=hms.minute, second=hms.second,
                     microsecond=hms.microsecond)
    return int(at.timestamp() * 1e9)


def extract(path, start_ns, end_ns, topics):
    initial, window = {}, []
    reader = BagReader(path)
    for topic, t, data in reader.messages():
        if topic not in topics:
            continue
        if t < start_ns:
            initial[topic] = (topic, t, data)
        elif t <= end_ns:
            window.append((topic, t, data))
    # Thin high-rate topics: keep the last message per (topic, tick).
    last_in_tick = {}
    kept = []
    for msg in window:
        topic, t, _ = msg
        if topic in THIN_TOPICS:
            last_in_tick[(topic, (t - start_ns) // TICK_NS)] = msg
        else:
            kept.append(msg)
    kept.extend(last_in_tick.values())
    records = sorted(list(initial.values()) + kept, key=lambda m: m[1])
    slimmer = Slimmer(reader.defs)
    return [(topic, t, slimmer.slim(topic, data)) for topic, t, data in records]


def write(out, start_ns, end_ns, records):
    opener = gzip.open if out.endswith(".gz") else open
    with opener(out, "wb") as f:
        f.write(MAGIC)
        f.write(struct.pack("<QQI", start_ns, end_ns, len(records)))
        for topic, t, data in records:
            name = topic.encode()
            f.write(struct.pack("<H", len(name)) + name)
            f.write(struct.pack("<QI", t, len(data)))
            f.write(data)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bag")
    ap.add_argument("--start", required=True)
    ap.add_argument("--duration", type=float, required=True)
    ap.add_argument("-o", "--out", required=True)
    ap.add_argument("--mode", choices=("planning", "control"), default="planning")
    args = ap.parse_args()
    start_ns = parse_start(args.start, args.bag)
    end_ns = start_ns + int(args.duration * 1e9)
    topics = CONTROL_TOPICS if args.mode == "control" else tuple(PLANNING_TOPICS)
    records = extract(args.bag, start_ns, end_ns, topics)
    write(args.out, start_ns, end_ns, records)
    counts = {}
    for topic, _, data in records:
        n, size = counts.get(topic, (0, 0))
        counts[topic] = (n + 1, size + len(data))
    for topic in sorted(counts):
        print("%-48s %5d msgs %8.1f KB" % (topic, counts[topic][0], counts[topic][1] / 1024))
    total = sum(s for _, s in counts.values())
    print("total %.1f KB -> %s" % (total / 1024, args.out), file=sys.stderr)


if __name__ == "__main__":
    main()
