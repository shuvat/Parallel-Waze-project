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


def convert(source, prefix):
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
            capacity = max(1, math.floor(length / 7.5))
            if one_way != "-1":
                roads.append((u, v, length, speed, capacity))
            if one_way not in ("yes", "true", "1"):
                roads.append((v, u, length, speed, capacity))

    if not roads:
        raise ValueError("No usable road segments in extract")
    with open(f"{prefix}.nodes", "w") as out:
        for _, lat, lon in nodes.values():
            print(lat, lon, file=out)
    with open(f"{prefix}.roads", "w") as out:
        for u, v, length, speed, capacity in roads:
            print(u, v, round(length, 3), speed, capacity, file=out)
    print(f"{len(nodes)} nodes, {len(roads)} directed roads")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source")
    parser.add_argument("prefix")
    args = parser.parse_args()
    convert(args.source, args.prefix)
