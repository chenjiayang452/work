#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Week5：把原始录包 week5_stop.bag 解成 CSV（不依赖 ROS / rosbag）。

用法（在 Week5/ 目录下）：
    python3 scripts/bag_to_csv.py /path/to/week5_stop.bag
    python3 scripts/bag_to_csv.py ../week5_stop.bag --out results/extract

录包为 ROS1 bag v2.0，chunk 用 LZ4 帧压缩；本脚本用纯标准库实现 LZ4 块解码，
逐条解析以下消息，字段原样保留（时间戳为消息头里的纳秒定时）：
    /odom        nav_msgs/Odometry                    -> odom.csv
    /amcl_pose   geometry_msgs/PoseWithCovariance...  -> amcl.csv
    /tf          tf2_msgs/TFMessage  (去掉 /tf_static) -> tf.csv
    /ascamera_hp60c_ln_1/rgb/image0  sensor_msgs/Image -> image.csv（只取头）
"""
import argparse
import csv
import hashlib
import math
import struct
import sys
from pathlib import Path

BAG_MAGIC = b"#ROSBAG V2.0"


# ------------------------------------------------------------------ LZ4 块
def lz4_block(src):
    dst = bytearray()
    i = 0
    n = len(src)
    while i < n:
        token = src[i]
        i += 1
        lit = token >> 4
        if lit == 15:
            while True:
                b = src[i]; i += 1; lit += b
                if b != 255:
                    break
        dst += src[i:i + lit]
        i += lit
        if i >= n:
            break
        off = src[i] | (src[i + 1] << 8)
        i += 2
        ml = token & 15
        if ml == 15:
            while True:
                b = src[i]; i += 1; ml += b
                if b != 255:
                    break
        ml += 4
        start = len(dst) - off
        if off >= ml:
            dst += dst[start:start + ml]
        else:
            pat = bytes(dst[start:start + off])
            dst += (pat * (ml // off + 1))[:ml]
    return dst


def lz4_frame(data):
    if data[:4] != b"\x04\x22\x4d\x18":
        raise ValueError("not an LZ4 frame")
    flg = data[4]
    pos = 6
    if flg & 0x08:
        pos += 8
    if flg & 0x01:
        pos += 4
    pos += 1
    out = bytearray()
    while pos + 4 <= len(data):
        (bs,) = struct.unpack_from("<I", data, pos)
        pos += 4
        if bs == 0:
            break
        raw = bool(bs & 0x80000000)
        size = bs & 0x7FFFFFFF
        blk = data[pos:pos + size]
        pos += size
        out += blk if raw else lz4_block(blk)
        if flg & 0x10:
            pos += 4
    return out


# ------------------------------------------------------------------ bag 读取
def parse_fields(buf):
    fields, pos, n = {}, 0, len(buf)
    while pos + 4 <= n:
        (flen,) = struct.unpack_from("<I", buf, pos)
        pos += 4
        if pos + flen > n:
            break
        raw = buf[pos:pos + flen]
        pos += flen
        if b"=" in raw:
            k, v = raw.split(b"=", 1)
            fields[k.decode("latin1")] = v
    return fields


def iter_records(fh):
    """顶层记录 -> (header_fields, data)。"""
    while True:
        b = fh.read(4)
        if len(b) < 4:
            return
        (hl,) = struct.unpack("<I", b)
        h = parse_fields(fh.read(hl))
        (dl,) = struct.unpack("<I", fh.read(4))
        data = fh.read(dl)
        yield h, data


def read_connections(path):
    conns = {}
    with open(path, "rb") as fh:
        magic = fh.readline()
        if not magic.startswith(BAG_MAGIC):
            raise ValueError("not a ROS bag v2.0 file: %r" % magic)
        for h, data in iter_records(fh):
            if h.get("op", b"\x00")[0] == 7:      # CONNECTION
                d = parse_fields(data)
                cid = struct.unpack("<I", h["conn"])[0]
                conns[cid] = {"topic": h["topic"].decode(),
                              "type": d.get("type", b"").decode(),
                              "md5sum": d.get("md5sum", b"").decode()}
    return conns


def read_header(data, p):
    """ROS Header: seq, stamp(sec,nsec), frame_id。返回 (seq, stamp_ns, frame_id, p)。"""
    seq = struct.unpack_from("<I", data, p)[0]
    sec, nsec = struct.unpack_from("<II", data, p + 4)
    ln = struct.unpack_from("<I", data, p + 12)[0]
    fid = data[p + 16:p + 16 + ln].decode("utf-8", "replace")
    return seq, sec * 10**9 + nsec, fid, p + 16 + ln


def main(argv=None):
    ap = argparse.ArgumentParser(description="week5_stop.bag -> CSV（纯标准库）")
    ap.add_argument("bag", help="录包路径")
    ap.add_argument("--out", default="results/extract", help="输出目录")
    a = ap.parse_args(argv)

    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    conns = read_connections(a.bag)
    print("topics:", {c["topic"]: c["type"] for c in conns.values()})

    f_odom = (out / "odom.csv").open("w", newline="", encoding="utf-8")
    w_odom = csv.writer(f_odom)
    w_odom.writerow(["stamp_ns", "frame_id", "child_frame_id", "x", "y", "z",
                     "qx", "qy", "qz", "qw", "vx", "vy", "vz", "wx", "wy", "wz"])
    f_amcl = (out / "amcl.csv").open("w", newline="", encoding="utf-8")
    w_amcl = csv.writer(f_amcl)
    w_amcl.writerow(["stamp_ns", "frame_id", "x", "y", "z", "qx", "qy", "qz", "qw"])
    f_tf = (out / "tf.csv").open("w", newline="", encoding="utf-8")
    w_tf = csv.writer(f_tf)
    w_tf.writerow(["stamp_ns", "parent", "child", "tx", "ty", "tz", "qx", "qy", "qz", "qw",
                   "source_topic"])
    f_img = (out / "image.csv").open("w", newline="", encoding="utf-8")
    w_img = csv.writer(f_img)
    w_img.writerow(["stamp_ns", "frame_id", "seq", "width", "height", "encoding"])

    n = 0
    bounds = {}
    with open(a.bag, "rb") as fh:
        fh.readline()
        for h, data in iter_records(fh):
            if h.get("op", b"\x00")[0] != 5:
                continue
            comp = h.get("compression", b"none")
            chunk = lz4_frame(data) if comp == b"lz4" else bytearray(data)
            p, nchunk = 0, len(chunk)
            while p + 8 <= nchunk:
                (mhl,) = struct.unpack_from("<I", chunk, p); p += 4
                mh = parse_fields(bytes(chunk[p:p + mhl])); p += mhl
                (mdl,) = struct.unpack_from("<I", chunk, p); p += 4
                md = bytes(chunk[p:p + mdl]); p += mdl
                if mh.get("op", b"\x00")[0] != 2:
                    continue
                cid = struct.unpack("<I", mh["conn"])[0]
                cinfo = conns.get(cid, {"topic": "", "type": ""})
                topic = cinfo["topic"]
                n += 1
                if topic == "/odom":
                    _seq, st, fid, q = read_header(md, 0)
                    ln = struct.unpack_from("<I", md, q)[0]
                    child = md[q + 4:q + 4 + ln].decode("utf-8", "replace")
                    q2 = q + 4 + ln
                    x, y, z = struct.unpack_from("<3d", md, q2)
                    qx, qy, qz, qw = struct.unpack_from("<4d", md, q2 + 24)
                    q3 = q2 + 24 + 32 + 36 * 8
                    vx, vy, vz = struct.unpack_from("<3d", md, q3)
                    wx, wy, wz = struct.unpack_from("<3d", md, q3 + 24)
                    w_odom.writerow([st, fid, child, x, y, z, qx, qy, qz, qw,
                                     vx, vy, vz, wx, wy, wz])
                elif topic == "/amcl_pose":
                    _seq, st, fid, q = read_header(md, 0)
                    x, y, z = struct.unpack_from("<3d", md, q)
                    qx, qy, qz, qw = struct.unpack_from("<4d", md, q + 24)
                    w_amcl.writerow([st, fid, x, y, z, qx, qy, qz, qw])
                elif topic in ("/tf", "/tf_static"):
                    q = 0
                    cnt = struct.unpack_from("<I", md, q)[0]
                    q += 4
                    for _ in range(cnt):
                        _seq, st, parent, q = read_header(md, q)
                        ln = struct.unpack_from("<I", md, q)[0]
                        child = md[q + 4:q + 4 + ln].decode("utf-8", "replace")
                        q += 4 + ln
                        tx, ty, tz = struct.unpack_from("<3d", md, q)
                        qx, qy, qz, qw = struct.unpack_from("<4d", md, q + 24)
                        q += 56
                        w_tf.writerow([st, parent, child, tx, ty, tz, qx, qy, qz, qw, topic])
                elif topic == "/ascamera_hp60c_ln_1/rgb/image0":
                    seq, st, fid, q = read_header(md, 0)
                    hgt, wid = struct.unpack_from("<II", md, q)
                    ln = struct.unpack_from("<I", md, q + 8)[0]
                    enc = md[q + 12:q + 12 + ln].decode()
                    w_img.writerow([st, fid, seq, wid, hgt, enc])
                if topic not in bounds:
                    bounds[topic] = [None, None, 0]
                bounds[topic][2] += 1

    for f in (f_odom, f_amcl, f_tf, f_img):
        f.close()
    print("messages parsed:", n)
    print("written to", out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
