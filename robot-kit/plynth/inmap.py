"""The building's zones, routes and keep-out mask, written in your robot's own map, bend and all.

    python3 -m plynth.inmap --env ../plynth-sandbox.env --bend floor2-bend.json --out building-in-my-map

For a robot that keeps its own map. A turn and a shift, which is all a transform can be, can't follow a map that bends.
This can: first line the maps up with `plynth.lineup ... --bend floor2-bend.json`, once, then run this each time the
building's files change. It fetches the floor's files and writes the same ones, by the same names, in your map's meters:

    zones-2.geojson                  each area
    route-2.geojson                  the route network, for Nav2's Route Server, if your company is given it
    keepout-2.yaml, keepout-2.png    the keep-out mask, for Nav2's Keepout Filter
    filters.yaml                     Nav2's parameters for that mask, in your map's frame

Load these with no transform: they are in your map already. Nothing about your map is sent.

An area only ever gets wider. Each covers where the bend puts it, where the turn and shift alone put it, and all between
the two, so if the bend is wrong somewhere the area is still where it would have been. The areas robots are sent to
(holding, charging, drop and home) are the exception: wider would say there's room where there isn't, so those are only
bent. The mask is wider by a cell all round as well.

From Python, for the places directions give: `load("floor2-bend.json").back(x_m, y_m)` is a point of the building's on
your map.

Exits 0 when the files are written, 2 when something is missing.
"""
import argparse
import json
import math
import os
import re
import struct
import sys
import zlib
from pathlib import Path

from plynth.client import GatewayError, RobotClient
from plynth.hello import env_file
from plynth.lineup import Bent, Map

STEP = 0.25     # m: how often along an area's edge the bend is followed
EDGE = 0.01     # m: an area is wider by this much all round, for what's between two steps
TILE = 16       # cells: the mask is worked out in squares this wide, those with nothing near left out
load = Bent.read
DESTINATIONS = ("holding", "charging", "drop", "home")  # areas robots are sent to: bent, never widened


def _hull(points):
    """The smallest shape with no dents round these points, anticlockwise (Andrew's monotone chain)."""
    points, out = sorted(set(points)), []
    for way in (points, points[::-1]):
        side = []
        for p in way:
            while len(side) > 1 and ((side[-1][0] - side[-2][0]) * (p[1] - side[-2][1])
                                     - (side[-1][1] - side[-2][1]) * (p[0] - side[-2][0])) <= 0:
                side.pop()
            side.append(p)
        out += side[:-1]
    return out


def _along(ring):
    """A ring's points, and more between them, STEP apart at most."""
    for (ax, ay), (bx, by) in zip(ring, ring[1:]):
        n = max(1, math.ceil(math.dist((ax, ay), (bx, by)) / STEP))
        for i in range(n):
            yield ax + (bx - ax) * i / n, ay + (by - ay) * i / n


def _area(bent, ring, wider):
    """A ring of the building's on your map: bent, and with wider, round where the turn and shift alone put it too."""
    at = [bent.back(x, y) for x, y in _along(ring)]
    if wider:
        at += [bent.lined.back(x, y) for x, y in _along(ring)]
        at = _hull([(round(x + i, 3), round(y + j, 3)) for x, y in at for i in (-EDGE, EDGE) for j in (-EDGE, EDGE)])
    return [[round(x, 3), round(y, 3)] for x, y in (*at, at[0])]


def zones(bent, data, frame="map"):
    """zones-<floor>.geojson, on your map."""
    return data | {"frame": frame, "features": [
        f | {"geometry": {"type": "Polygon", "coordinates": [
            _area(bent, ring, f["properties"].get("kind") not in DESTINATIONS) for ring in f["geometry"]["coordinates"]]}}
        for f in data["features"]]}


def route(bent, data, frame="map"):
    """route-<floor>.geojson, or a trip's, on your map: each node where the bend puts it, its lines straight between."""
    at, out = lambda p: [round(v, 3) for v in bent.back(*p[:2])], []
    for f in data["features"]:
        told, lines = dict(f["properties"]), f["geometry"]["coordinates"]
        meta = told.get("metadata") or {}
        if f["geometry"]["type"] == "Point":
            told["frame"] = frame
            if "heading_deg" in meta:  # anticlockwise from the building's east: from your map's x
                meta = told["metadata"] = meta | {"heading_deg": round((meta["heading_deg"] - math.degrees(bent.lined.turn)) % 360, 1)}
            if "region" in meta:
                there = [at(p) for p in zip(meta["region"]["x_values"], meta["region"]["y_values"])]
                told["metadata"] = meta | {"region": {"x_values": [p[0] for p in there], "y_values": [p[1] for p in there]}}
        out.append(f | {"properties": told, "geometry": f["geometry"] | {
            "coordinates": at(lines) if f["geometry"]["type"] == "Point" else [[at(p) for p in line] for line in lines]}})
    return data | {"frame": frame, "features": out}


def mask(bent, yaml, image):
    """The keep-out mask on your map: (its YAML, its PNG), its rows along your map's axes. A cell is kept out where the
    building's mask is, at the cell bent, at the cell only turned and shifted, or anywhere between the two."""
    m = Map(yaml, image)
    # what's kept out, a cell wider every way: a cell of yours lies over up to four of theirs, turned
    kept, blank = [], bytes(m.w)
    rows = [m.solid[r * m.w:(r + 1) * m.w] for r in range(m.h)]
    for r in range(m.h):
        near = [int.from_bytes(row, "big") for row in rows[max(0, r - 1):r + 2]]
        n = 0
        for v in near:
            n |= v | v << 8 | v >> 8
        kept.append((n & (1 << 8 * m.w) - 1).to_bytes(m.w, "big") if n else blank)
    edge = [(m.x0 + c * m.res, m.y0 + r * m.res) for c, r in ((0, 0), (m.w, 0), (m.w, m.h), (0, m.h), (0, 0))]
    far = max(map(abs, bent.u), default=0.0) * 1.5  # no shift is longer
    at = [bent.lined.back(x, y) for x, y in edge]
    x0, y0 = (math.floor((min(p[k] for p in at) - far) / m.res - 1) * m.res for k in (0, 1))
    w, h = (math.ceil((max(p[k] for p in at) + far - o) / m.res) + 1 for k, o in ((0, x0), (1, y0)))
    out = [bytearray(b"\xff") * w for _ in range(h)]
    reach = int((TILE * m.res + far) / m.res) + 2
    for tr in range(0, h, TILE):
        for tc in range(0, w, TILE):
            x, y = bent.lined(x0 + (tc + TILE / 2) * m.res, y0 + (h - tr - TILE / 2) * m.res)
            c, r = int((x - m.x0) / m.res), m.h - 1 - int((y - m.y0) / m.res)
            lo, hi = max(0, c - reach), max(0, c + reach + 1)
            if not any(kept[i].find(1, lo, hi) >= 0 for i in range(max(0, r - reach), min(m.h, r + reach + 1))):
                continue
            for i in range(tr, min(h, tr + TILE)):
                for j in range(tc, min(w, tc + TILE)):
                    x, y = bent.lined(x0 + (j + .5) * m.res, y0 + (h - i - .5) * m.res)
                    dx, dy = bent.shift(x, y)
                    n = math.ceil(math.hypot(dx, dy) / m.res) or 1
                    for k in range(n + 1):
                        c = math.floor((x + dx * k / n - m.x0) / m.res)
                        r = m.h - 1 - math.floor((y + dy * k / n - m.y0) / m.res)
                        if 0 <= c < m.w and 0 <= r < m.h and kept[r][c]:
                            out[i][j] = 0
                            break
    part = lambda kind, data: struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))  # noqa: E731
    # what isn't kept out is see-through, as in the building's own: Nav2 reads that as unknown, and leaves your map as it is
    png = (b"\x89PNG\r\n\x1a\n" + part(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0, 0, 0, 0))
           + part(b"tRNS", struct.pack(">H", 255)) + part(b"IDAT", zlib.compress(b"".join(b"\0" + row for row in out)))
           + part(b"IEND", b""))
    version = re.search(r"# version (\w+)", yaml)
    said = "\n".join(row for row in yaml.splitlines() if not row.startswith("#"))
    said = re.sub(r"(?m)^origin:.*$", f"origin: [{x0:.3f}, {y0:.3f}, 0.0]", said)
    return (f"# The building's keep-out mask on your robot's own map, bend and all (plynth.inmap)\n"
            f"# version {version[1] if version else 'unknown'}\n{said}\n"), png


def filters(text, floor, frame="map"):
    """filters.yaml for a mask in your map's frame. The building's own notes in it are about a mask in the building's."""
    said = "\n".join(row for row in text.splitlines() if not row.startswith("#"))
    return ("# Nav2's parameters for the keep-out mask on your robot's own map (plynth.inmap). It needs no transform.\n"
            "# How to load it: /docs/guide-ros2\n" + said.replace(f'"plynth/{floor}"', f'"{frame}"') + "\n")


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python3 -m plynth.inmap", description=__doc__.splitlines()[0])
    parser.add_argument("--env", help="a file of GATEWAY_URL, GATEWAY_ROBOT_ID and GATEWAY_ROBOT_SECRET (plynth-sandbox.env)")
    parser.add_argument("--bend", required=True, help="the file plynth.lineup --bend wrote for the floor")
    parser.add_argument("--out", required=True, help="the folder to write to")
    parser.add_argument("--frame", default="map", help="your map's frame in ROS (map)")
    args = parser.parse_args(argv)
    env = {**os.environ, **(env_file(args.env) if args.env else {})}
    missing = [k for k in ("GATEWAY_URL", "GATEWAY_ROBOT_ID", "GATEWAY_ROBOT_SECRET") if not env.get(k)]
    if missing:
        print(f"Missing {', '.join(missing)}: pass --env with your robot's file.", file=sys.stderr)
        return 2
    try:
        bent = load(args.bend)
    except (OSError, ValueError, KeyError, TypeError) as e:
        print(f"The bend can't be read: {e}", file=sys.stderr)
        return 2
    robot = RobotClient(env["GATEWAY_URL"], env["GATEWAY_ROBOT_ID"], env["GATEWAY_ROBOT_SECRET"],
                        pin=env.get("GATEWAY_TLS_PIN"))
    floor, files, left = bent.floor, {}, []
    get = lambda name: robot.fetch(f"/v1/ros/{floor}/{name}")  # noqa: E731
    try:
        said, files[f"keepout-{floor}.png"] = mask(bent, get(f"keepout-{floor}.yaml").decode(), get(f"keepout-{floor}.png"))
        files[f"keepout-{floor}.yaml"] = said.encode()
        files["filters.yaml"] = filters(get("filters.yaml").decode(), floor, args.frame).encode()
    except GatewayError as e:
        print(f"The building didn't give floor {floor}'s keep-out mask: {e}", file=sys.stderr)
        return 2
    for name, turned in ((f"zones-{floor}.geojson", zones), (f"route-{floor}.geojson", route)):
        try:
            files[name] = json.dumps(turned(bent, json.loads(get(name)), args.frame)).encode()
        except GatewayError as e:
            left.append(f"{name}: {e}")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for name, data in files.items():  # each whole or not at all: a robot may be reading the last one
        (out / f".{name}").write_bytes(data)
        (out / f".{name}").replace(out / name)
        print(f"  {out / name}")
    for why in left:
        print(f"Not given, so not written (one from an earlier run is old): {why}", file=sys.stderr)
    print(f"Floor {floor}, on your own map. Load them with no transform, and run this again when the building's versions change.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
