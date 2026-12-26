"""Line your robot's own map up with the building's, by the walls both have.

    python3 -m plynth.lineup --env ../plynth-sandbox.env --floor 2 --map floor2.yaml --at secure-door 12.4 3.1

--map is the map your robot made (a ROS map_server YAML, its image a PGM or a PNG). --at is one spot you know on both:
a place's ID, as the building lists it, and where your map has it, in meters. Give a second --at if the building looks
alike both ways round. Take the floor from the elevator, never from this: two floors of one outline can both line up.
It fetches the building's floor map and turns yours until the walls agree.

Your map never leaves this computer. What it prints is the turn and shift between the two, how well they agree, how
much your map bends, and where each door and landing is on your map. Those spots place your map on the floor: put four
or more under Your Map on your company's page, or, in a building, give them to its people (--spots writes them to a
file).

Exits 0 when the maps line up, 1 when they don't, 2 when something is missing.
"""
import argparse
import array
import json
import math
import os
import random
import re
import struct
import sys
import zlib
from pathlib import Path

from plynth.client import GatewayError, RobotClient
from plynth.hello import env_file

REACH = 2.0      # m: a wall farther than this from any of the building's pulls on nothing
POINTS = 2500    # of your map's wall points, picked at random: more changed nothing in simulation
ON_WALL = 0.20   # m: this close to one of the building's walls is on it
ENOUGH = 0.6     # this much of your walls on the building's, or the maps don't line up: on 36 real maps the right floor
                 # gave 0.605 or more, and another floor of the same outline up to 0.58. Too close to tell floors by it
ALIKE = 1.15     # another way round this close to the best one is one too many
NEAR = 10.0       # m: the walls round a place that say where it is
GIVE = 0.6       # m: how far a place may be pulled from where the whole map puts it by the walls round it


# ---- reading maps

def _pnm(data):
    """An 8-bit PGM (map_saver's own): (width, height, its bytes, row 0 at the top)."""
    m = re.match(rb"P5\s+(?:#[^\n]*\s+)*(\d+)\s+(?:#[^\n]*\s+)*(\d+)\s+(?:#[^\n]*\s+)*(\d+)\s", data)
    if not m or int(m[3]) != 255:
        raise ValueError("the map's image must be an 8-bit binary PGM (P5) or a PNG")
    w, h = int(m[1]), int(m[2])
    return w, h, data[m.end():m.end() + w * h]


def _png(data):
    """An 8-bit PNG, not interlaced: (width, height, its grey, row 0 at the top). See-through is unknown: 205."""
    at, body, w, h, depth, colour, laced = 8, b"", 0, 0, 0, 0, 0
    while at < len(data):
        n, kind = struct.unpack(">I4s", data[at:at + 8])
        if kind == b"IHDR":
            w, h, depth, colour, _, _, laced = struct.unpack(">IIBBBBB", data[at + 8:at + 21])
        elif kind == b"IDAT":
            body += data[at + 8:at + 8 + n]
        at += 12 + n
    size = {0: 1, 2: 3, 4: 2, 6: 4}.get(colour)
    if depth != 8 or laced or not size:
        raise ValueError("the map's PNG must be 8-bit grey or colour, not interlaced")
    raw, line, out = zlib.decompress(body), w * size, bytearray()
    before = bytearray(line)
    for r in range(h):
        kind, row = raw[r * (line + 1)], bytearray(raw[r * (line + 1) + 1:(r + 1) * (line + 1)])
        if kind == 2:
            row = bytearray((a + b) & 255 for a, b in zip(row, before))
        elif kind:
            for i in range(line):
                left, up = row[i - size] if i >= size else 0, before[i]
                if kind == 1:
                    add = left
                elif kind == 3:
                    add = (left + up) // 2
                else:
                    corner = before[i - size] if i >= size else 0
                    p = left + up - corner
                    add = min((abs(p - left), 0, left), (abs(p - up), 1, up), (abs(p - corner), 2, corner))[2]
                row[i] = (row[i] + add) & 255
        before = row
        if size == 1:
            out += row
        elif size == 2:
            out += bytes(v if a == 255 else 205 for v, a in zip(row[::2], row[1::2]))
        else:
            grey = [(row[i] + row[i + 1] + row[i + 2]) // 3 for i in range(0, line, size)]
            out += bytes(grey if size == 3 else [v if a == 255 else 205 for v, a in zip(grey, row[3::4])])
    return w, h, bytes(out)


class Map:
    """What stands solid on a map_server map, in the map's own meters."""

    def __init__(self, yaml, image):
        """yaml: its text. image: its image file's bytes."""
        said = dict(re.findall(r"(?m)^(\w+):[ \t]*(.+?)[ \t]*(?:#.*)?$", yaml))
        self.res = float(said["resolution"])
        self.x0, self.y0, self.yaw = (float(v) for v in said["origin"].strip("[] ").split(","))
        self.w, self.h, grey = (_png if image[:4] == b"\x89PNG" else _pnm)(image)
        # map_server: 1 - value / 255, the other way round with negate; over occupied_thresh is occupied
        cut, flip = float(said.get("occupied_thresh", .65)), said.get("negate", "0").lower() in ("1", "true")
        self.solid = grey.translate(bytes(int((v if flip else 255 - v) / 255 > cut) for v in range(256)))

    @classmethod
    def read(cls, path):
        text = Path(path).read_text()
        image = re.search(r"(?m)^image:[ \t]*(.+?)[ \t]*$", text)
        if not image:
            raise ValueError(f"{path} names no image")
        return cls(text, (Path(path).parent / image[1].strip("\"'")).read_bytes())

    def walls(self):
        """The edge of everything solid, as points in the map's meters."""
        w, s, out = self.w, self.solid, []
        turn, tilt = math.cos(self.yaw), math.sin(self.yaw)
        for r in range(self.h):
            at = s.find(1, r * w, (r + 1) * w)
            while at >= 0:
                c = at - r * w
                if not (0 < c < w - 1 and 0 < r < self.h - 1 and s[at - 1] and s[at + 1] and s[at - w] and s[at + w]):
                    x, y = (c + .5) * self.res, (self.h - r - .5) * self.res
                    out.append((self.x0 + x * turn - y * tilt, self.y0 + x * tilt + y * turn))
                at = s.find(1, at + 1, (r + 1) * w)
        return out

    def field(self):
        """How far each pixel is from anything solid, in pixels, up to REACH: down then up, a step 1 and a diagonal
        1.41 (a few per cent long at worst). For a map in its own frame, unturned."""
        w, far = self.w, REACH / self.res
        blank, d = array.array("f", [far]) * w, []
        for rows in (range(self.h), range(self.h - 1, -1, -1)):
            before = blank
            for r in rows:
                if len(d) < self.h:
                    row = array.array("f", (0.0 if v else far for v in self.solid[r * w:(r + 1) * w]))
                    d.append(row)
                else:
                    row = d[r]
                if row.count(far) < w or before.count(far) < w:
                    for along in (range(w), range(w - 1, -1, -1)):
                        step, last = 1 if along.step > 0 else -1, far
                        for c in along:
                            best = row[c]
                            if best:
                                side = c - step
                                best = min(best, last + 1, before[c] + 1,
                                           (before[side] if 0 <= side < w else far) + 1.4142)
                                row[c] = best
                            last = best
                before = row
        return d


# ---- lining up

class Lined:
    """A turn and a shift taking your map's meters to the building's."""

    def __init__(self, turn, dx, dy):
        self.turn, self.dx, self.dy = math.atan2(math.sin(turn), math.cos(turn)), dx, dy

    def __call__(self, x, y):
        c, s = math.cos(self.turn), math.sin(self.turn)
        return c * x - s * y + self.dx, s * x + c * y + self.dy

    def back(self, x, y):
        c, s = math.cos(self.turn), math.sin(self.turn)
        return c * (x - self.dx) + s * (y - self.dy), c * (y - self.dy) - s * (x - self.dx)


def _solve(a, b):
    """x of a x = b, three by three (Cramer's rule)."""
    det = lambda m: (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                     + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(a)
    return [det([[b[r] if c == k else a[r][c] for c in range(3)] for r in range(3)]) / d for k in range(3)]


class Fit:
    """The building's walls, for a map's wall points to be pulled onto."""

    def __init__(self, ours):
        self.ours, self.d, self.far = ours, ours.field(), REACH / ours.res

    def off(self, x, y):
        """How far a point is from the building's nearest wall, in meters, and which way that grows."""
        m = self.ours
        c, r = int((x - m.x0) / m.res), m.h - 1 - int((y - m.y0) / m.res)
        if not (1 < c < m.w - 2 and 1 < r < m.h - 2):
            return REACH, 0.0, 0.0
        d = self.d
        return d[r][c] * m.res, (d[r][c + 2] - d[r][c - 2]) / 4, (d[r - 2][c] - d[r + 2][c]) / 4

    def pull(self, points, start, rounds, wide=1.0, hold=None):
        """Turn and shift `points` from `start` until their walls lie on the building's, by least squares, a point
        counting for less the farther off it is, so what the plan doesn't show is left out. hold: how far, in meters,
        it may be moved from `start`. (a Lined, how far off a point is on average, up to a meter.)"""
        n = len(points)
        mx, my = sum(p[0] for p in points) / n, sum(p[1] for p in points) / n
        turn, (cx, cy) = start.turn, start(mx, my)
        fx, fy, lost = cx, cy, 0.0
        for i in range(rounds + 1):
            c, s, width = math.cos(turn), math.sin(turn), max(.15, wide * .85 ** i)
            h, b, lost = [[1e-6 if r == k else 0.0 for k in range(3)] for r in range(3)], [0.0] * 3, 0.0
            for x, y in points:
                ax, ay = c * (x - mx) - s * (y - my), s * (x - mx) + c * (y - my)
                d, gx, gy = self.off(cx + ax, cy + ay)
                lost += min(d, 1.0)
                if d >= REACH * .95:
                    continue
                w = 1 / (1 + (d / width) ** 2) ** 2
                j = (gy * ax - gx * ay, gx, gy)
                for r in range(3):
                    b[r] -= w * j[r] * d
                    for k in range(3):
                        h[r][k] += w * j[r] * j[k]
            if i == rounds:
                break
            if hold:  # as if each tenth of the points said "stay", to within `hold`
                keep = n / 10 * (.1 / hold) ** 2
                h[0][0] += keep * NEAR ** 2
                h[1][1], h[2][2] = h[1][1] + keep, h[2][2] + keep
                b[0] -= keep * NEAR ** 2 * (turn - start.turn)
                b[1], b[2] = b[1] - keep * (cx - fx), b[2] - keep * (cy - fy)
            step = _solve(h, b)
            turn, cx, cy = turn + step[0], cx + step[1], cy + step[2]
        c, s = math.cos(turn), math.sin(turn)
        return Lined(turn, cx - c * mx + s * my, cy - s * mx - c * my), lost / n


def line_up(theirs, ours, known, places=None, seed=0):
    """Your map (a Map) lined up with the building's (a Map), from spots known on both: [((x, y) on yours, (x, y) on
    the building's), ..], one or more. places: {ID: (x, y)}, the building's. The result, as a dict:

    lined: the turn and shift, a Lined. on_walls: how much of your walls lands on the building's. other: how far off
    the best other way round is, as a share of this one's (under ALIKE, the two can't be told apart). spots: each place
    your map covers, with where the walls round it put it on your map. bend_m: how far those are from where the one
    turn and shift puts them, all but one in twenty. ok, and why not."""
    rng = random.Random(seed)
    walls = theirs.walls()
    if len(walls) < 100:
        raise ValueError("your map has almost no walls")
    points, fit = rng.sample(walls, min(POINTS, len(walls))), Fit(ours)
    (tx, ty), (bx, by) = known[0]
    if len(known) > 1:
        (ux, uy), (vx, vy) = known[1]
        if math.dist(known[0][0], known[1][0]) < 1 or math.dist(known[0][1], known[1][1]) < 1:
            raise ValueError("the two spots must be over a meter apart")
        turn = math.atan2(vy - by, vx - bx) - math.atan2(uy - ty, ux - tx)
        turns = [turn + math.radians(a) for a in (-6, -3, 0, 3, 6)]
    else:
        turns = [math.radians(a) for a in range(0, 360, 4)]
    few, tries = points[:300], []
    for turn in turns:
        c, s = math.cos(turn), math.sin(turn)
        tries.append(fit.pull(few, Lined(turn, bx - c * tx + s * ty, by - s * tx - c * ty), 12))
    tries.sort(key=lambda t: t[1])
    there = lambda a, b: math.dist(a(tx, ty), b(tx, ty)) < 1 and abs(Lined(a.turn - b.turn, 0, 0).turn) < math.radians(8)
    kept = []
    for lined, _ in tries:
        if len(kept) < 4 and not any(there(lined, k) for k in kept):
            kept.append(lined)
    best = sorted((fit.pull(points, k, 40) for k in kept), key=lambda t: t[1])
    lined, lost = best[0]
    rest = [t[1] for t in best[1:] if not there(t[0], lined)]
    on = sum(fit.off(*lined(x, y))[0] <= ON_WALL for x, y in points) / len(points)
    spots, moved = {}, []
    for name, (x, y) in (places or {}).items():
        at = lined.back(x, y)
        near = [p for p in walls if math.dist(p, at) < NEAR]
        if len(near) < 60:  # your map doesn't go there
            continue
        here, _ = fit.pull(rng.sample(near, min(500, len(near))), lined, 15, wide=.5, hold=GIVE)
        spots[name] = here.back(x, y)
        moved.append(math.dist(spots[name], at))
    out = {"lined": lined, "on_walls": on, "other": min(rest) / max(lost, 1e-9) if rest else math.inf, "spots": spots,
           "bend_m": sorted(moved)[math.ceil(.95 * len(moved)) - 1] if moved else None}
    out["why"] = ("the building looks alike another way round: give a second --at, well away from the first"
                  if out["other"] < ALIKE and len(known) < 2 else
                  f"only {on:.0%} of your walls land on the building's: check the floor, the --at spots, and that your map"
                  " is of this building" if on < ENOUGH else None)
    return out | {"ok": out["why"] is None}


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python3 -m plynth.lineup", description=__doc__.splitlines()[0])
    parser.add_argument("--env", help="a file of GATEWAY_URL, GATEWAY_ROBOT_ID and GATEWAY_ROBOT_SECRET (plynth-sandbox.env)")
    parser.add_argument("--floor", required=True, help="the building's name for the floor")
    parser.add_argument("--map", required=True, help="your map of it: a map_server YAML, its image beside it")
    parser.add_argument("--at", nargs=3, action="append", required=True, metavar=("PLACE", "X", "Y"),
                        help="a place's ID, and where your map has it, in meters")
    parser.add_argument("--spots", help="write the spots known on both to this file, as JSON")
    args = parser.parse_args(argv)
    env = {**os.environ, **(env_file(args.env) if args.env else {})}
    missing = [k for k in ("GATEWAY_URL", "GATEWAY_ROBOT_ID", "GATEWAY_ROBOT_SECRET") if not env.get(k)]
    if missing:
        print(f"Missing {', '.join(missing)}: pass --env with your robot's file.", file=sys.stderr)
        return 2
    robot = RobotClient(env["GATEWAY_URL"], env["GATEWAY_ROBOT_ID"], env["GATEWAY_ROBOT_SECRET"],
                        pin=env.get("GATEWAY_TLS_PIN"))
    base = f"/v1/ros/{args.floor}"
    try:
        ours = Map(robot.fetch(f"{base}/floor-{args.floor}.yaml").decode(), robot.fetch(f"{base}/floor-{args.floor}.png"))
        nodes = json.loads(robot.fetch(f"{base}/route-{args.floor}.geojson"))["features"]
    except GatewayError as e:
        print(f"The building didn't give floor {args.floor}'s map: {e}\nLining up needs the whole floor, which its owner"
              " gives your company.", file=sys.stderr)
        return 2
    # a door's, an exit's or an elevator landing's name is its node's: door:<id>
    places = {f["id"].split(":", 1)[1]: tuple(f["geometry"]["coordinates"][:2]) for f in nodes
              if f["geometry"]["type"] == "Point" and str(f.get("id", "")).split(":")[0] in ("door", "exit", "elevator")}
    unknown = [p for p, _, _ in args.at if p not in places]
    if unknown:
        print(f"No {', '.join(unknown)} on floor {args.floor}. It has {', '.join(sorted(places))}.", file=sys.stderr)
        return 2
    try:
        got = line_up(Map.read(args.map), ours, [((float(x), float(y)), places[p]) for p, x, y in args.at], places)
    except (OSError, ValueError, KeyError) as e:
        print(f"Your map can't be read: {e}", file=sys.stderr)
        return 2
    lined = got["lined"]
    print(f"{got['on_walls']:.0%} of your map's walls land on the building's.")
    if not got["ok"]:
        print(f"Not lined up: {got['why']}.")
        return 1
    x, y = lined.back(0, 0)
    print(f"Lined up. The building's corner is at x {x:.2f}, y {y:.2f} on your map, turned {math.degrees(-lined.turn):.1f} degrees.")
    print(f"  ros2 run tf2_ros static_transform_publisher --x {x:.3f} --y {y:.3f} --yaw {-lined.turn:.4f}"
          f" --frame-id map --child-frame-id plynth/{args.floor}")
    if got["bend_m"] is not None:
        print(f"Your map bends: places are up to {got['bend_m']:.2f} m from where that puts them.")
    for name, (x, y) in sorted(got["spots"].items()):
        print(f"  {name}: x {x:.2f}, y {y:.2f} on your map")
    if args.spots:
        Path(args.spots).write_text(json.dumps({"floor": args.floor, "bend_m": got["bend_m"], "spots": [
            {"place": n, "x": round(x, 3), "y": round(y, 3)} for n, (x, y) in sorted(got["spots"].items())]}, indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
