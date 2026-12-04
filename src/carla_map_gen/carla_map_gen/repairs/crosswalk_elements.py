#!/usr/bin/env python3
"""Give every crosswalk lanelet a crosswalk regulatory element that refers to it.

The towns' crosswalk lanelets have no crosswalk regulatory element (Town03 73, Town05 66,
Town10 16; scensim #27, doc-071): neither the source pack nor crdesigner writes one, and
autoware_lanelet2_map_validator counts each lanelet (`mapping.crosswalk.
missing_regulatory_elements`). This repair adds, for each crosswalk lanelet no crosswalk element
refers to, one element:

    <relation id="<fresh>">
      <member type="relation" ref="<crosswalk lanelet>" role="refers"/>
      <tag k="type" v="regulatory_element"/><tag k="subtype" v="crosswalk"/>
    </relation>

and nothing else. No `ref_line` and no polygon, and no road lanelet is made to reference the
element: Autoware 1.5's crosswalk module finds crosswalks on its path through the routing graph
and stops `stop_distance_from_crosswalk` (3.5 m) before them, and it uses an element's stop
lines only when the path's road lanelets reference it, so driving is not expected to change. A
version that links the road lanelets (and so moves where Autoware stops) is a separate decision.

New ids are above every id in the map. Idempotent: a lanelet that has an element keeps it, and a
second run adds nothing. The first edit keeps a `.orig` copy (shared with the other repairs).
Run after `subtypes`, which types the crosswalk lanelets.

    python3 -m carla_map_gen.repairs.crosswalk_elements <map dir, root of towns, or .osm> [--dry-run]
"""

import argparse
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path


def tags(el):
    return {t.get("k"): t.get("v") for t in el.findall("tag")}


def repair(path, dry=False):
    """One map. Returns the ids of the crosswalk lanelets given an element, in map order."""
    tree = ET.parse(path)
    root = tree.getroot()
    rels = list(root.iter("relation"))
    covered = {m.get("ref") for r in rels
               if tags(r).get("type") == "regulatory_element" and tags(r).get("subtype") == "crosswalk"
               for m in r.findall("member") if m.get("role") == "refers"}
    bare = [r.get("id") for r in rels
            if tags(r).get("type") == "lanelet" and tags(r).get("subtype") == "crosswalk"
            and r.get("id") not in covered]
    if bare and not dry:
        next_id = 1 + max(int(e.get("id")) for e in root if e.get("id", "").lstrip("-").isdigit())
        for lanelet in bare:
            rel = ET.SubElement(root, "relation", id=str(next_id))
            ET.SubElement(rel, "member", type="relation", ref=lanelet, role="refers")
            ET.SubElement(rel, "tag", k="type", v="regulatory_element")
            ET.SubElement(rel, "tag", k="subtype", v="crosswalk")
            next_id += 1
        backup = Path(str(path) + ".orig")
        if not backup.exists():
            shutil.copy(path, backup)
        tree.write(path, encoding="UTF-8", xml_declaration=True)
    return bare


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
        added = repair(p, a.dry_run)
        name = p.parent.name if p.name == "lanelet2_map.osm" else p.name
        print(f"  {name}: {len(added)} crosswalk lanelet(s) given a crosswalk regulatory element"
              + (" (dry run)" if a.dry_run else ""))


if __name__ == "__main__":
    main()
