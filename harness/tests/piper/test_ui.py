import numpy as np
from PyQt5.QtCore import QPoint, Qt
from PyQt5.QtTest import QTest
from PyQt5.QtWidgets import QApplication

from rua_harness.real.piper.demo import Demo
from rua_harness.real.piper.model import CAMS, SIDES, Buffer, settings
from rua_harness.real.piper.ui import Window


def test_demo_has_shared_table():
    s = Demo().snapshot()
    assert s.ready
    for name in CAMS:
        view = s.views[name]
        uv = view.lens.pixel([0.0, 0.0, 0.0], view.transform)
        np.testing.assert_allclose(view.pick(*np.rint(uv).astype(int)), [0, 0, 0], atol=0.004)
        assert any(view.lens.pixel(view.tcps[k][:3, 3], view.transform) for k in SIDES)


def test_letterbox_click_and_freeze(tmp_path):
    app = QApplication.instance() or QApplication([])
    demo = Demo()
    w = Window(demo.snapshot, demo.cfg, True, tmp_path)
    w.show()
    app.processEvents()
    color = w.tiles["head", "rgb"]
    w.pause.click()
    assert w.pause.shortcut().toString() == "Space"
    snap = w.snap
    for tile in [color, w.tiles["head", "depth"]]:
        QTest.mouseClick(tile, Qt.LeftButton, pos=tile.rect().center())
        assert "XYZ" in w.result.text()
        assert tile.pixel(QPoint(-1, 0)) is None
    w.refresh()
    assert w.snap is snap
    w.save()
    assert list(tmp_path.glob("*.png"))
    w.close()


def test_no_hardware():
    app = QApplication.instance() or QApplication([])
    b = Buffer(settings())
    w = Window(lambda: b.snapshot(3), b.cfg, False, None)
    w.show()
    app.processEvents()
    assert w.tiles["head", "rgb"].pixel(QPoint(0, 0)) is None
    assert not w.snap.ready
    w.close()


def test_frozen_multi_view_comparison_and_reset(tmp_path):
    app = QApplication.instance() or QApplication([])
    d = Demo()
    w = Window(d.snapshot, d.cfg, True, tmp_path)
    w.show()
    app.processEvents()
    w.pick("head", (320, 200))
    w.pick("right_wrist", (320, 200))
    assert "0.0 mm" in w.comparison.text()
    w.pause.click()
    assert w.pause.shortcut().toString() == "Space"
    assert not w.comparison.text() and "XYZ" not in w.result.text()
    w.close()


def test_pixel_center_when_downsampled():
    from rua_harness.real.piper.ui import Tile

    _app = QApplication.instance() or QApplication([])
    t = Tile("head", "rgb", None)
    t.resize(320, 240)
    t.display(Demo().snapshot().views["head"], None)
    assert t.pixel(QPoint(319, 219)) == (639, 399)
    assert t.pixel(QPoint(200, 19)) is None


def test_estimated_tcp_marked_in_observer(tmp_path):
    app = QApplication.instance() or QApplication([])
    demo = Demo()
    demo.cfg["calibration"] = {"tcp_source": {"left": "urdf_pad_midpoint", "right": "config"}}
    window = Window(demo.snapshot, demo.cfg, True, tmp_path)
    app.processEvents()
    assert "模型估算" in window.arms["left"][3].text()
    assert "模型估算" not in window.arms["right"][3].text()
    window.close()
