#!/usr/bin/env python3
"""Remove traffic-light elements no lanelet refers to, and stop lines and lights nothing names.

Town05 (and town05_ring_110kmh) carry 10 ways typed `stop_line` that no regulatory element
names, and Town10 21 such ways and two traffic-light elements (37148, 37150) that no lanelet
refers to (scensim #28, doc-081). autoware_lanelet2_map_validator counts them
(`stop_line.missing_regulatory_elements`, `traffic_light.missing_referrers`); driving never
meets them, since no lanelet leads to them. As `far_traffic_lights` does for an element nothing
uses, they are removed rather than given an element:

1. a traffic-light regulatory element that no relation names as a `regulatory_element` goes;
2. then a way typed `stop_line` or `traffic_light` that no relation names any more goes;
3. then the nodes of those ways that no other way and no relation uses go.

Run after the repairs that remove elements (far_traffic_lights, right_of_way): what they leave
behind is then collected too. Idempotent: a second run finds nothing. The first edit keeps a
`.orig` copy (shared with the other repairs, whichever runs first).

    python3 -m carla_map_gen.repairs.orphan_signals <map dir, root of towns, or .osm> [--dry-run]
"""

import argparse
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

KINDS = ("stop_line", "traffic_light")


def tags(el):
    return {t.get("k"): t.get("v") for t in el.findall("tag")}


def repair(path, dry=False):
    """One map. Returns (removed element ids, removed way ids), each sorted."""
    tree = ET.parse(path)
    root = tree.getroot()
    rels = list(root.iter("relation"))
    referred = {m.get("ref") for r in rels for m in r.findall("member")
                if m.get("type") == "relation" and m.get("role") == "regulatory_element"}
    lonely = [r for r in rels
              if tags(r).get("type") == "regulatory_element"
              and tags(r).get("subtype") == "traffic_light" and r.get("id") not in referred]
    for r in lonely:
        root.remove(r)
    named = {m.get("ref") for r in root.iter("relation") for m in r.findall("member")
             if m.get("type") == "way"}
    gone = [w for w in root.findall("way")
            if tags(w).get("type") in KINDS and w.get("id") not in named]
    freed = {nd.get("ref") for w in gone for nd in w.findall("nd")}
    for w in gone:
        root.remove(w)
    used = {nd.get("ref") for w in root.iter("way") for nd in w.findall("nd")}
    used |= {m.get("ref") for r in root.iter("relation") for m in r.findall("member")
             if m.get("type") == "node"}
    for n in root.findall("node"):
        if n.get("id") in freed and n.get("id") not in used:
            root.remove(n)
    removed = sorted(r.get("id") for r in lonely)
    ways = sorted(w.get("id") for w in gone)
    if (removed or ways) and not dry:
        backup = Path(str(path) + ".orig")
        if not backup.exists():
            shutil.copy(path, backup)
        tree.write(path, encoding="UTF-8", xml_declaration=True)
    return removed, ways


def maps(target):
    target = Path(target)
    if target.is_file():
        return [target]
    one = target / "lanelet2_map.osm"
    return [one] if one.exists() else sorted(target.glob("*/lanelet2_map.osm"))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("target", help="a map directory, a root of town directories, or a .osm")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)
    for p in maps(a.target):
        removed, ways = repair(p, a.dry_run)
        name = p.parent.name if p.name == "lanelet2_map.osm" else p.name
        print(f"  {name}: {len(removed)} traffic-light element(s) no lanelet refers to removed"
              f"{' (' + ', '.join(removed) + ')' if removed else ''}; {len(ways)} stop-line or "
              "light way(s) nothing names removed" + (" (dry run)" if a.dry_run else ""))


if __name__ == "__main__":
    main()
