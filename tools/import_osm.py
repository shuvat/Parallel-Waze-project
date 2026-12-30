"""Convert an OSM XML or PBF extract into the two files read by graph_load."""

import argparse
import math
import re

import osmium


DEFAULT_SPEED = {
    "motorway": 100, "trunk": 80, "primary": 60, "secondary": 50,
    "tertiary": 40, "residential": 30, "unclassified": 30,
    "living_street": 10, "service": 15,
}


def speed_kmh(text, fallback):
    match = re.fullmatch(r"(\d+(?:\.\d+)?)\s*(mph|km/h)?", text.strip().lower())
    if not match:
        return fallback
    value = float(match[1]) * (1.609344 if match[2] == "mph" else 1)
    return value if 0 < value <= 200 else fallback


def lanes_per_direction(tags, kind, one_way):
    match = re.match(r"\d+", tags.get("lanes", ""))
    if not match:
        return 2 if kind in ("motorway", "trunk") else 1
    total = min(int(match[0]), 8)
    return max(1, total if one_way else total // 2)


def merge_bends(count, roads):
    """Remove points that only shape a road, so that a road runs from junction to
    junction. Cars need segments longer than themselves. Only roads with equal speed
    and lanes are joined. Returns (kept node ids, roads)."""
    roads = dict(enumerate(roads))
    into, out = [set() for _ in range(count)], [set() for _ in range(count)]
    for i, (u, v, *_) in roads.items():
        out[u].add(i)
        into[v].add(i)
    kept = []
    for v in range(count):
        pairs = [(i, o) for i in into[v] for o in out[v] if roads[i][0] != roads[o][1]]
        ends = {roads[i][0] for i in into[v]} | {roads[o][1] for o in out[v]}
        same = len({roads[i][3:] for i in into[v] | out[v]}) == 1
        # One way through (1 in, 1 out) or one two-way street (2 in, 2 out).
        if not (same and v not in ends and len(ends) == 2 and
                len(pairs) == len(into[v]) == len(out[v])):
            kept.append(v)
            continue
        for i, o in sorted(pairs):
            a, b = roads[i], roads[o]
            roads[i] = (a[0], b[1], a[2] + b[2], *a[3:])
            out[v].discard(o)
            into[b[1]].discard(o)
            into[b[1]].add(i)
            del roads[o]
        into[v].clear()
    return kept, [roads[i] for i in sorted(roads)]


def convert(source, prefix, junctions_only=False):
    nodes = {}
    roads = []
    for way in osmium.FileProcessor(str(source)).with_locations():
        if not way.is_way():
            continue
        tags = way.tags
        kind = tags.get("highway", "")
        fallback = DEFAULT_SPEED.get(kind)
        if kind.endswith("_link") and kind[:-5] in DEFAULT_SPEED:
            fallback = 30
        access = next((tags[k] for k in ("motorcar", "motor_vehicle", "vehicle", "access")
                       if k in tags), "yes")
        if not fallback or access in ("no", "private") or tags.get("area") == "yes":
            continue

        implicit = kind == "motorway" or tags.get("junction") == "roundabout"
        one_way = tags.get("oneway", "yes" if implicit else "no")
        speed = speed_kmh(tags.get("maxspeed", ""), fallback)
        lanes = lanes_per_direction(tags, kind, one_way != "no")
        refs = list(way.nodes)
        for a, b in zip(refs, refs[1:]):
            if not a.location.valid() or not b.location.valid():
                continue
            length = osmium.geom.haversine_distance(a.location, b.location)
            if length < 0.001:
                continue
            for node in (a, b):
                if node.ref not in nodes:
                    nodes[node.ref] = (len(nodes), node.lat, node.lon)
            u, v = nodes[a.ref][0], nodes[b.ref][0]
            if one_way != "-1":
                roads.append((u, v, length, speed, lanes))
            if one_way not in ("yes", "true", "1"):
                roads.append((v, u, length, speed, lanes))

    if not roads:
        raise ValueError("No usable road segments in extract")
    points = [(lat, lon) for _, lat, lon in nodes.values()]
    if junctions_only:
        kept, roads = merge_bends(len(points), roads)
        new_id = {old: i for i, old in enumerate(kept)}
        points = [points[old] for old in kept]
        roads = [(new_id[u], new_id[v], *rest) for u, v, *rest in roads]
    with open(f"{prefix}.nodes", "w") as out:
        for lat, lon in points:
            print(lat, lon, file=out)
    with open(f"{prefix}.roads", "w") as out:
        for u, v, length, speed, lanes in roads:
            capacity = max(1, math.floor(length * lanes / 7.5))
            print(u, v, round(length, 3), speed, capacity, file=out)
    print(f"{len(points)} nodes, {len(roads)} directed roads")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("prefix")
    parser.add_argument("--junctions-only", action="store_true",
                        help="merge road points that are not junctions (for the simulation)")
    args = parser.parse_args()
    convert(args.source, args.prefix, args.junctions_only)
