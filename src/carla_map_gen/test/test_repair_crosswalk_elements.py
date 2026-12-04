"""Unit tests for carla_map_gen.repairs.crosswalk_elements (scensim #27, doc-071).

The towns' crosswalk lanelets (Town03 73, Town05 66, Town10 16) have no crosswalk regulatory
element, which autoware_lanelet2_map_validator counts (`mapping.crosswalk.
missing_regulatory_elements`). The repair adds one element per crosswalk lanelet, referring to
it, and nothing else: no road lanelet is made to reference the elements, so Autoware's crosswalk
module stops as before (3.5 m before a crosswalk on its path). A synthetic map, no ROS:

    python3 -m pytest src/carla_map_gen/test/test_repair_crosswalk_elements.py
"""

import sys as _sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

_sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # carla_map_gen
from carla_map_gen import repair as runner  # noqa: E402
from carla_map_gen.repairs import crosswalk_elements as cw  # noqa: E402

MAP = """<?xml version="1.0" encoding="UTF-8"?>
<osm version="0.6">
<node id="1" lat="0" lon="0"/><node id="2" lat="0" lon="0"/>
<node id="3" lat="0" lon="0"/><node id="4" lat="0" lon="0"/>
<way id="10"><nd ref="1"/><nd ref="2"/><tag k="type" v="line_thin"/></way>
<way id="11"><nd ref="3"/><nd ref="4"/><tag k="type" v="line_thin"/></way>
<way id="12"><nd ref="1"/><nd ref="3"/><tag k="type" v="line_thin"/></way>
<way id="13"><nd ref="2"/><nd ref="4"/><tag k="type" v="line_thin"/></way>
<relation id="20"><member type="way" ref="10" role="left"/><member type="way" ref="11" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>
<relation id="21"><member type="way" ref="12" role="left"/><member type="way" ref="13" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="crosswalk"/></relation>
<relation id="22"><member type="way" ref="13" role="left"/><member type="way" ref="12" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="crosswalk"/></relation>
<relation id="30"><member type="relation" ref="22" role="refers"/><tag k="type" v="regulatory_element"/><tag k="subtype" v="crosswalk"/></relation>
<relation id="23"><member type="way" ref="11" role="left"/><member type="way" ref="10" role="right"/><tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>
</osm>
"""


def crosswalk_elements(path):
    """{crosswalk lanelet id: [element ids referring to it]}"""
    out = {}
    for r in ET.parse(path).getroot().iter("relation"):
        t = {x.get("k"): x.get("v") for x in r.findall("tag")}
        if t.get("type") == "regulatory_element" and t.get("subtype") == "crosswalk":
            for m in r.findall("member"):
                if m.get("role") == "refers":
                    out.setdefault(m.get("ref"), []).append(r.get("id"))
    return out


def everything_but_crosswalk_elements(path):
    """Every node, way and relation as bytes, the crosswalk elements left out."""
    keep = []
    for el in ET.parse(path).getroot():
        t = {x.get("k"): x.get("v") for x in el.findall("tag")}
        if el.tag == "relation" and t.get("subtype") == "crosswalk" \
                and t.get("type") == "regulatory_element":
            continue
        keep.append(ET.tostring(el))
    return keep


class CrosswalkElements(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / "lanelet2_map.osm"
        self.path.write_text(MAP)

    def test_each_crosswalk_lanelet_gets_one_element_referring_to_it(self):
        added = cw.repair(self.path)
        self.assertEqual(len(added), 1)
        els = crosswalk_elements(self.path)
        self.assertEqual(set(els), {"21", "22"})
        self.assertEqual(els["22"], ["30"])  # the one it had is kept, none added
        self.assertEqual(len(els["21"]), 1)
        new = els["21"][0]
        self.assertGreater(int(new), 30)  # a fresh id, above every one in the map
        self.assertTrue(Path(str(self.path) + ".orig").exists())

    def test_road_lanelets_and_everything_else_are_byte_identical(self):
        """No road lanelet references an element: the crosswalk module stops as before."""
        before = everything_but_crosswalk_elements(self.path)
        cw.repair(self.path)
        self.assertEqual(everything_but_crosswalk_elements(self.path), before)
        for r in ET.parse(self.path).getroot().iter("relation"):
            roles = [m.get("role") for m in r.findall("member")]
            if r.get("id") in ("20", "23"):
                self.assertNotIn("regulatory_element", roles)

    def test_a_second_run_adds_nothing(self):
        cw.repair(self.path)
        text = self.path.read_text()
        self.assertEqual(cw.repair(self.path), [])
        self.assertEqual(self.path.read_text(), text)

    def test_a_dry_run_changes_nothing(self):
        self.assertEqual(len(cw.repair(self.path, dry=True)), 1)
        self.assertEqual(self.path.read_text(), MAP)

    def test_it_is_one_of_the_repairs(self):
        names = [m for m, _ in runner.STEPS]
        self.assertIn("crosswalk_elements", names)
        self.assertLess(names.index("subtypes"), names.index("crosswalk_elements"))


if __name__ == "__main__":
    unittest.main()
