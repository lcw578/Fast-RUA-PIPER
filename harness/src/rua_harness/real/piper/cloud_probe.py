"""One frozen PiPER observation, loopback inference and local geometry. No execution channel."""

import argparse
import json
import tempfile
import time
from pathlib import Path

import cv2
import httpx
import numpy as np

from ...runtime.conversation import Conversation
from ...runtime.llm import Gateway, GatewayError
from ...vision.sam3_client import Sam3Client
from .cameras import PiPERCameras
from .client import Replay
from .model import CAMS
from .perception import SAM, surface

# The gateway exposes the served model name. DFlash is the serving method,
# not part of the model identifier returned by /health.
MODEL = "fast-rua-qwen27b"
BASE = "http://127.0.0.1:48710"


def health():
    with httpx.Client(timeout=5, trust_env=False) as http:
        gateway = http.get(BASE + "/health").raise_for_status().json()
        if not isinstance(gateway, dict) or gateway.get("ready") is not True:
            raise RuntimeError(f"unhealthy endpoint {BASE}")
        if gateway.get("model") != MODEL:
            raise RuntimeError(f"expected model {MODEL}")
        sam = http.get(SAM + "/health").raise_for_status().json()
        if not isinstance(sam, dict) or not any(
            sam.get(k) is True for k in ("ok", "ready", "healthy")
        ) and sam.get("status") not in ("ok", "healthy", "ready"):
            raise RuntimeError(f"unhealthy endpoint {SAM}")


def describe(cams, target):
    chat = Conversation("You inspect static images. Answer in plain text without code or tools.")
    chat.user(
        f"For each named view describe whether the {target} is fully visible, partly visible or absent. "
        "State its image location and any occlusion. Be concise.",
        [chat.picture(cams.views[name].image, name) for name in CAMS],
    )
    gateway = Gateway(BASE + "/v1", "unused", MODEL, stream=False, reasoning_effort=None,
                      max_tokens=384, retries=0, request_timeout_s=45)
    try:
        answer = gateway.ask(chat.wire(), [], deadline=time.monotonic() + 50)
    finally:
        gateway.close()
    if answer.calls or answer.finish_reason in ("tool_calls", "function_call") or answer.raw_message.get("function_call"):
        raise RuntimeError("unexpected tool call, discarded")
    if not answer.text.strip() or answer.finish_reason == "length":
        raise RuntimeError("missing or incomplete model response")
    return dict(text=answer.text, seconds=answer.seconds)


def probe(frame, target):
    meta, arrays = Replay(frame).fetch()
    cams = PiPERCameras(meta, arrays)
    health()
    report = dict(frame_id=meta["frame_id"], mode=meta["mode"], skew_ms=meta["skew_ms"],
                  calibration_sha256=meta.get("calibration", {}).get("calibration_sha256"),
                  read_only=True, calibration_verified=False, target=target, model=MODEL,
                  description=describe(cams, target), views={}, located_views=[])
    run = Path(tempfile.mkdtemp(dir=Path(frame).parent, prefix="cloud-"))
    report["run"] = str(run)
    panels = []
    with Sam3Client(SAM) as sam:
        for name in CAMS:
            view = cams.depth_views[name]
            start = time.monotonic()
            masks = sam.segment(view.image, text=target, min_score=0.5)
            elapsed = time.monotonic() - start
            picture = cv2.cvtColor(view.image, cv2.COLOR_RGB2BGR)
            info = dict(surface_m=None, reason="no mask" if not masks else "multiple masks")
            if len(masks) == 1:
                seg = masks[0]
                if not 0.5 <= seg.score <= 1:
                    raise RuntimeError("invalid SAM3 score")
                info = surface(view, seg.mask)
                info["score"] = seg.score
                contours, _ = cv2.findContours(seg.mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
                cv2.drawContours(picture, contours, -1, (0, 255, 255), 2)
                if info["surface_m"] is not None:
                    report["located_views"].append(name)
                    px = cams.to_pixel(info["surface_m"], name)
                    if px:
                        cv2.drawMarker(picture, tuple(map(round, px)), (0, 0, 255), markerSize=12, thickness=2)
            report["views"][name] = dict(info, candidates=len(masks), seconds=elapsed)
            cv2.putText(picture, name + " " + info.get("reason", "surface"), (8, 24),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 180, 255), 2)
            panels.append(picture)
    if not cv2.imwrite(str(run / "overlay.png"), np.hstack(panels)):
        raise OSError("overlay write failed")
    (run / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--send-rgb", type=Path, metavar="FRAME.RUA", help="send only this frame's three RGB images")
    parser.add_argument("--target", default="checkerboard")
    args = parser.parse_args()
    try:
        if not args.send_rgb:
            health()
            print(f"{MODEL} and SAM3 healthy, no images sent")
            return 0
        result = probe(args.send_rgb, args.target)
        print(json.dumps(result, indent=2, ensure_ascii=False, allow_nan=False))
        return 0 if result["located_views"] else 3
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, httpx.HTTPError, GatewayError, cv2.error) as exc:
        parser.error(str(exc))


if __name__ == "__main__":
    raise SystemExit(main())
