from coop_slam_mapping.grid import Grid, MapConfig
from coop_slam_mapping.replay import RunData
from coop_slam_mapping.save_map import save_map


def test_save_map_pgm_yaml(tmp_path):
    g = Grid(resolution=0.5, origin_x=-1.0, origin_y=2.0, width=4, height=3)
    g.logodds[1, 2] = 0.9;  g.observed[1, 2] = True    # occupied hit
    g.logodds[0, 0] = -2.0; g.observed[0, 0] = True    # clearly free
    prefix = str(tmp_path / "map")
    save_map(prefix, g, MapConfig(), RunData(processed_scans=7))

    raw = open(prefix + ".pgm", "rb").read()
    assert raw.startswith(b"P5\n4 3\n255\n")
    pix = list(raw[-12:])                      # 12 pixels, image rows top to bottom
    # flipped: grid row 0 is the LAST image row; grid row 1 is the middle one
    assert pix[2 * 4 + 0] == 254               # grid (row 0, col 0): free
    assert pix[1 * 4 + 2] == 0                 # grid (row 1, col 2): occupied
    assert pix.count(205) == 10                # everything else unknown

    yaml_text = open(prefix + ".yaml").read()
    assert "resolution: 0.5" in yaml_text
    assert "origin: [-1.0, 2.0, 0.0]" in yaml_text
    assert "image: map.pgm" in yaml_text