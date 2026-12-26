"""Model traffic is intercepted in memory. No ROS, sockets or GPU required."""
import base64
import json
import sys

import cv2
import numpy as np
import pytest

pytestmark = pytest.mark.skipif(sys.version_info < (3, 11), reason="Harness environment only")


@pytest.fixture
def frame(tmp_path):
    from rua_harness.real.piper.transport import write_frame

    keys = ("head", "left_wrist", "right_wrist")
    k = [[100, 0, 40], [0, 100, 30], [0, 0, 1]]
    pose = np.eye(4)
    pose[0, 3] = 0.25
    cam = dict(width=80, height=60, k=k, d=[], world_rgb=np.eye(4).tolist(), world_depth=pose.tolist())
    meta = dict(mode="ros", frame_id="test", skew_ms=12, cameras=dict.fromkeys(keys, cam))
    arrays = {}
    for i, key in enumerate(keys):
        depth = np.full((60, 80), 0.5, np.float32)
        depth[30, 40] = 2.0
        arrays[key] = (np.full((60, 80, 3), 50 + i, np.uint8), depth)
    path = tmp_path / "frame.rua"
    with path.open("wb") as stream:
        write_frame(stream, meta, arrays)
    return path


@pytest.fixture
def service(monkeypatch):
    import httpx

    from rua_harness.vision.sam3_client import image_id

    state = dict(model="fast-rua-qwen27b", posts=[], reply={"content": "checkerboard visible"})
    mask = np.zeros((60, 80), np.uint8)
    mask[20:41, 30:51] = 255
    data = base64.b64encode(cv2.imencode(".png", mask)[1]).decode()
    state["masks"] = [dict(png_b64=data, score=0.93, box=[30, 20, 50, 40])]

    def respond(request):
        assert request.url.host == "127.0.0.1"
        path = request.url.path
        if request.method == "GET":
            if path == "/health":
                return httpx.Response(200, json={"ready": True, "model": state["model"]})
            raise AssertionError(f"unexpected GET {path}")
        state["posts"].append(path)
        body = json.loads(request.content)
        if path == "/v1/chat/completions":
            assert not body.get("tools") and not body.get("stream")
            assert body["model"] == "fast-rua-qwen27b"
            content = body["messages"][-1]["content"]
            assert sum(p["type"] == "image_url" for p in content) == 3
            return httpx.Response(200, json={"choices": [dict(message=state["reply"], finish_reason="stop")]})
        if path == "/image":
            assert set(body) == {"rgb_b64", "shape"}
            rgb = np.frombuffer(base64.b64decode(body["rgb_b64"]), np.uint8).reshape(60, 80, 3)
            return httpx.Response(200, json={"image_id": image_id(rgb)})
        assert path == "/segment" and body["text"] == "checkerboard"
        return httpx.Response(200, json={"masks": state["masks"]})

    monkeypatch.setattr(httpx.HTTPTransport, "handle_request", lambda self, request: respond(request))
    return state


def test_replay_uses_depth_pose_and_filters_outlier(frame, service):
    from rua_harness.real.piper.cloud_probe import probe

    report = probe(frame, "checkerboard")
    assert report["frame_id"] == "test" and report["read_only"]
    assert report["located_views"] == ["head", "left_wrist", "right_wrist"]
    assert service["posts"].count("/image") == 3
    assert report["views"]["head"]["surface_m"] == pytest.approx([0.25, 0.0, 0.5], abs=0.001)


def test_refuse_wrong_model_before_upload(frame, service):
    from rua_harness.real.piper.cloud_probe import probe

    service["model"] = "other"
    with pytest.raises(RuntimeError, match="model"):
        probe(frame, "checkerboard")
    assert not service["posts"]


def test_no_tools(frame, service):
    from rua_harness.real.piper.cloud_probe import probe

    service["reply"]["tool_calls"] = [{"function": {"name": "goto"}}]
    with pytest.raises(RuntimeError, match="tool"):
        probe(frame, "checkerboard")
    assert service["posts"] == ["/v1/chat/completions"]


def test_missing_masks(frame, service):
    from rua_harness.real.piper.cloud_probe import probe

    service["masks"] = []
    report = probe(frame, "checkerboard")
    assert not report["located_views"]
    assert report["views"]["head"]["surface_m"] is None


@pytest.mark.parametrize("bad", ["border", "holes", "split", "empty"])
def test_no_unsupported_estimate(frame, bad):
    from rua_harness.real.piper.cameras import PiPERCameras
    from rua_harness.real.piper.client import Replay
    from rua_harness.real.piper.cloud_probe import surface

    view = PiPERCameras(*Replay(frame).fetch()).depth_views["head"]
    mask = np.zeros((60, 80), bool)
    mask[20:40, 30:50] = True
    view.depth = view.depth.copy()
    if bad == "border":
        mask[:20, 30:50] = True
    elif bad == "holes":
        view.depth[:] = 0
    elif bad == "split":
        view.depth[:30] = 1.0
    else:
        mask[:] = False
    assert surface(view, mask)["surface_m"] is None
