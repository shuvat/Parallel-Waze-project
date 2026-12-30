"""Run with the Python environment containing osmium from the repo root."""

from pathlib import Path
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory() as folder:
    source = Path(folder) / "tiny.osm"
    source.write_text("""<osm version="0.6">
    <node id="100" lat="1" lon="1"/>
    <node id="300" lat="1" lon="1.001"/>
    <node id="400" lat="1" lon="1.002"/>
    <way id="1"><nd ref="100"/><nd ref="300"/>
      <tag k="highway" v="primary"/><tag k="maxspeed" v="25 mph"/></way>
    <way id="2"><nd ref="300"/><nd ref="400"/>
      <tag k="highway" v="residential"/><tag k="oneway" v="-1"/></way>
    <way id="3"><nd ref="100"/><nd ref="300"/>
      <tag k="highway" v="motorway"/></way>
    <way id="4"><nd ref="100"/><nd ref="400"/>
      <tag k="highway" v="service"/><tag k="access" v="private"/></way>
    <way id="5"><nd ref="100"/><nd ref="400"/>
      <tag k="highway" v="footway"/></way>
    </osm>""")
    prefix = Path(folder) / "map"
    subprocess.run([sys.executable, "tools/import_osm.py", source, prefix], check=True)
    assert len(prefix.with_suffix(".nodes").read_text().splitlines()) == 3
    edges = [line.split() for line in prefix.with_suffix(".roads").read_text().splitlines()]
    assert [e[:2] for e in edges] == [["0", "1"], ["1", "0"], ["2", "1"], ["0", "1"]]
    assert 111 < float(edges[0][2]) < 112 and float(edges[0][3]) == 40.2336
    assert float(edges[2][3]) == 30 and int(edges[2][4]) == 14

    # 1 - 2 - 3 is one two-way street with a bend; 3 -> 4 -> 5 one-way with 2 lanes.
    # Junction 3 has a third road, and road 5 - 3 closes a triangle.
    source.write_text("""<osm version="0.6">
    <node id="1" lat="1" lon="1"/><node id="2" lat="1" lon="1.001"/>
    <node id="3" lat="1" lon="1.002"/><node id="4" lat="1" lon="1.003"/>
    <node id="5" lat="1" lon="1.004"/>
    <way id="1"><nd ref="1"/><nd ref="2"/><nd ref="3"/><tag k="highway" v="residential"/></way>
    <way id="2"><nd ref="3"/><nd ref="4"/><nd ref="5"/><tag k="highway" v="primary"/>
      <tag k="oneway" v="yes"/><tag k="lanes" v="2"/></way>
    <way id="3"><nd ref="5"/><nd ref="3"/><tag k="highway" v="residential"/></way>
    </osm>""")
    subprocess.run([sys.executable, "tools/import_osm.py", "--junctions-only", source, prefix], check=True)
    assert len(prefix.with_suffix(".nodes").read_text().splitlines()) == 3
    edges = [line.split() for line in prefix.with_suffix(".roads").read_text().splitlines()]
    assert sorted(e[:2] for e in edges) == [["0", "1"], ["1", "0"], ["1", "2"], ["1", "2"], ["2", "1"]]
    bend = next(e for e in edges if e[:2] == ["0", "1"])
    wide = next(e for e in edges if float(e[3]) == 60)
    assert 222 < float(bend[2]) < 224 and int(bend[4]) == 29
    assert wide[:2] == ["1", "2"] and int(wide[4]) == 59
    print("OSM import tests passed")
