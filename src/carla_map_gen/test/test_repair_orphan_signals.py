"""Unit tests for carla_map_gen.repairs.orphan_signals (scensim #28, doc-081).

Town05 and Town10 carry stop lines no regulatory element names (10 and 21), and Town10 two
traffic-light elements no lanelet refers to; autoware_lanelet2_map_validator counts both
(`stop_line.missing_regulatory_elements`, `traffic_light.missing_referrers`). A synthetic map,
no ROS:

    python3 -m pytest src/carla_map_gen/test/test_repair_orphan_signals.py
"""

import sys as _sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

_sys.path.insert(0, str(Path(__file__).resolve().parents[1]))  # carla_map_gen
from carla_map_gen import repair as runner  # noqa: E402
from carla_map_gen.repairs import orphan_signals as orphan  # noqa: E402


class _Map:
    def __init__(self):
        self.next_id = 100
        self.nodes, self.ways, self.rels = [], [], []

    def _id(self):
        self.next_id += 1
        return str(self.next_id)

    def node(self):
        nid = self._id()
        self.nodes.append(f'<node id="{nid}" lat="0" lon="0"/>')
        return nid

    def way(self, kind, nodes=None):
        ids = nodes or [self.node(), self.node()]
        wid = self._id()
        nds = "".join(f'<nd ref="{i}"/>' for i in ids)
        self.ways.append(f'<way id="{wid}">{nds}<tag k="type" v="{kind}"/></way>')
        return wid, ids

    def light_element(self, stop_line, light):
        rid = self._id()
        self.rels.append(f'<relation id="{rid}"><member type="way" ref="{stop_line}" role="ref_line"/>'
                         f'<member type="way" ref="{light}" role="refers"/>'
                         '<tag k="type" v="regulatory_element"/><tag k="subtype" v="traffic_light"/>'
                         '</relation>')
        return rid

    def lanelet(self, elements=()):
        left, _ = self.way("line_thin")
        right, _ = self.way("line_thin")
        rid = self._id()
        regs = "".join(f'<member type="relation" ref="{e}" role="regulatory_element"/>'
                       for e in elements)
        self.rels.append(f'<relation id="{rid}"><member type="way" ref="{left}" role="left"/>'
                         f'<member type="way" ref="{right}" role="right"/>{regs}'
                         '<tag k="type" v="lanelet"/><tag k="subtype" v="road"/></relation>')
        return rid

    def write(self, path):
        Path(path).write_text('<?xml version="1.0" encoding="UTF-8"?>\n<osm version="0.6">\n'
                              + "\n".join(self.nodes + self.ways + self.rels) + "\n</osm>\n")


def ids(path, tag):
    return {e.get("id") for e in ET.parse(path).getroot().iter(tag)}


class OrphanSignals(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / "lanelet2_map.osm"
        m = _Map()
        # a light in use: a lanelet refers to its element
        self.used_line, _ = m.way("stop_line")
        self.used_light, _ = m.way("traffic_light")
        self.used_el = m.light_element(self.used_line, self.used_light)
        m.lanelet([self.used_el])
        # a stop line nothing names (Town05's 10, Town10's 21)
        self.orphan_line, self.orphan_nodes = m.way("stop_line")
        # a light element no lanelet refers to (Town10's 37148, 37150), with its light and line
        self.lonely_line, self.lonely_line_nodes = m.way("stop_line")
        self.lonely_light, _ = m.way("traffic_light")
        self.lonely_el = m.light_element(self.lonely_line, self.lonely_light)
        # a stop line nothing names whose first node a curb also uses: that node stays
        self.curb, self.curb_nodes = m.way("curbstone")
        self.shared_line, self.shared_nodes = m.way("stop_line", [self.curb_nodes[0], m.node()])
        m.write(self.path)

    def test_orphans_go_with_their_nodes_and_the_rest_stays(self):
        removed_elements, removed_ways = orphan.repair(self.path)
        self.assertEqual(removed_elements, [self.lonely_el])
        self.assertEqual(sorted(removed_ways), sorted([self.orphan_line, self.lonely_line,
                                                      self.lonely_light, self.shared_line]))
        ways, rels, nodes = ids(self.path, "way"), ids(self.path, "relation"), ids(self.path, "node")
        self.assertIn(self.used_line, ways)
        self.assertIn(self.used_light, ways)
        self.assertIn(self.used_el, rels)
        self.assertIn(self.curb, ways)
        self.assertNotIn(self.lonely_el, rels)
        for n in self.orphan_nodes + self.lonely_line_nodes + [self.shared_nodes[1]]:
            self.assertNotIn(n, nodes)
        self.assertIn(self.curb_nodes[0], nodes)
        self.assertTrue(Path(str(self.path) + ".orig").exists())

    def test_a_second_run_finds_nothing(self):
        orphan.repair(self.path)
        text = self.path.read_text()
        self.assertEqual(orphan.repair(self.path), ([], []))
        self.assertEqual(self.path.read_text(), text)

    def test_a_dry_run_changes_nothing(self):
        text = self.path.read_text()
        removed_elements, removed_ways = orphan.repair(self.path, dry=True)
        self.assertEqual(removed_elements, [self.lonely_el])
        self.assertEqual(len(removed_ways), 4)
        self.assertEqual(self.path.read_text(), text)
        self.assertFalse(Path(str(self.path) + ".orig").exists())

    def test_it_runs_after_the_repairs_that_remove_elements(self):
        names = [m for m, _ in runner.STEPS]
        self.assertIn("orphan_signals", names)
        for before in ("far_traffic_lights", "right_of_way"):
            self.assertLess(names.index(before), names.index("orphan_signals"))


if __name__ == "__main__":
    unittest.main()
