"""Publish the three authored Tianji RGB cameras from Isaac Sim.

The data collector runs in the normal Tianji Python environment while the
renderer must run inside Isaac Sim.  This module keeps that boundary small: it
creates transient Replicator render products on the USD's existing calibrated
camera prims, JPEG-encodes the latest synchronized render, and serves a cached
JSON snapshot over localhost HTTP.

Capture timestamps use the host CLOCK_MONOTONIC clock.  Linux monotonic time is
shared by processes on the same host, so marvin_web can compare these values to
its robot subscription timestamps without clock conversion.
"""

from __future__ import annotations

import base64
import hashlib
import io
import json
import logging
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

import numpy as np
from PIL import Image

log = logging.getLogger("marvin.twin.cameras")

RENDER_WIDTH = 640
RENDER_HEIGHT = 480

CAMERA_SPECS = (
    {
        "id": "3",
        "label": "Isaac head camera",
        "position": "head",
        "prim_path": "/Marvin_M6_Robotiq/Link_Base/TianjiCamera_3",
        "render_product": "/Marvin_M6_Robotiq/RenderProducts/TianjiCamera_3_640x480",
    },
    {
        "id": "2",
        "label": "Isaac left wrist camera",
        "position": "left_wrist",
        "prim_path": "/Marvin_M6_Robotiq/Link7_L/TianjiCamera_2",
        "render_product": "/Marvin_M6_Robotiq/RenderProducts/TianjiCamera_2_640x480",
    },
    {
        "id": "1",
        "label": "Isaac right wrist camera",
        "position": "right_wrist",
        "prim_path": "/Marvin_M6_Robotiq/Link7_R/TianjiCamera_1",
        "render_product": "/Marvin_M6_Robotiq/RenderProducts/TianjiCamera_1_640x480",
    },
)


def mono_us() -> int:
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC) // 1_000


def _rgb_array(value, width=RENDER_WIDTH, height=RENDER_HEIGHT) -> np.ndarray:
    """Normalize Replicator's RGB/RGBA output to contiguous uint8 HWC RGB."""
    if isinstance(value, dict):
        value = value.get("data")
    if value is None:
        raise ValueError("annotator returned no data")
    arr = np.asarray(value)
    if arr.size == 0:
        raise ValueError("annotator returned an empty frame")
    if arr.ndim == 1 and arr.size in (height * width * 3, height * width * 4):
        arr = arr.reshape(height, width, -1)
    if arr.ndim != 3 or arr.shape[0] != height or arr.shape[1] != width or arr.shape[2] < 3:
        raise ValueError(f"unexpected RGB frame shape {arr.shape}, expected ({height},{width},3/4)")
    arr = arr[..., :3]
    if np.issubdtype(arr.dtype, np.floating):
        scale = 255.0 if float(np.nanmax(arr)) <= 1.0 else 1.0
        arr = np.clip(arr * scale, 0, 255).astype(np.uint8)
    elif arr.dtype != np.uint8:
        arr = np.clip(arr, 0, 255).astype(np.uint8)
    return np.ascontiguousarray(arr)


def _jpeg(rgb: np.ndarray, quality: int) -> bytes:
    out = io.BytesIO()
    Image.fromarray(rgb, mode="RGB").save(out, format="JPEG", quality=quality, subsampling=1)
    return out.getvalue()


def _jsonable_usd_value(value):
    """Convert common Gf/Vt/Sdf values to JSON without importing pxr here."""
    if value is None or isinstance(value, (str, bool, int, float)):
        return value
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {str(key): _jsonable_usd_value(item) for key, item in value.items()}
    # Sdf.AssetPath and similar path wrappers are more useful as paths than as
    # their repr. Do this before the generic iterable conversion.
    path = getattr(value, "path", None)
    if isinstance(path, str):
        return path
    try:
        return [_jsonable_usd_value(item) for item in value]
    except TypeError:
        return str(value)


def _usd_attr(prim, name, default=None):
    try:
        value = prim.GetAttribute(name).Get()
    except Exception:
        return default
    return default if value is None else value


def _pair(value, default):
    try:
        if value is not None and len(value) >= 2:
            return float(value[0]), float(value[1])
    except (TypeError, ValueError):
        pass
    return float(default[0]), float(default[1])


def _file_identity(path):
    """Return a stable identity for a local USD, or just its URI/path."""
    if not path:
        return None
    value = str(path)
    result = {"path": value}
    try:
        if not os.path.isfile(value):
            return result
        real_path = os.path.realpath(value)
        stat = os.stat(real_path)
        digest = hashlib.sha256()
        with open(real_path, "rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
        result.update({
            "real_path": real_path,
            "size_bytes": int(stat.st_size),
            "mtime_ns": int(stat.st_mtime_ns),
            "sha256": digest.hexdigest(),
        })
    except OSError as exc:
        # Provenance enrichment must not prevent the existing RGB service from
        # starting when a remote/read-only layer cannot be hashed locally.
        result["identity_error"] = str(exc)
    return result


def _camera_calibration(stage, spec, width=RENDER_WIDTH, height=RENDER_HEIGHT):
    """Read one composed USD camera and express its calibration explicitly."""
    from pxr import UsdGeom

    prim = stage.GetPrimAtPath(spec["prim_path"])
    if not prim.IsValid():
        raise ValueError(f"camera prim not found: {spec['prim_path']}")
    if not prim.IsA(UsdGeom.Camera):
        raise ValueError(f"camera prim has type {prim.GetTypeName()!r}: {spec['prim_path']}")

    usd_attributes = {}
    for attr in prim.GetAttributes():
        try:
            value = attr.Get()
            error = None
        except Exception as exc:
            value = None
            error = str(exc)
        entry = {
            "type": str(attr.GetTypeName()),
            "authored": bool(attr.HasAuthoredValueOpinion()),
            "value": _jsonable_usd_value(value),
        }
        if error:
            entry["error"] = error
        usd_attributes[attr.GetName()] = entry

    # Prefer the applied OpenCV lens schema. Its values are authored in pixels
    # for imageSize; scale them if the collector's render resolution differs.
    lens_prefix = "omni:lensdistortion:opencvPinhole:"
    lens_size = _pair(_usd_attr(prim, lens_prefix + "imageSize"), (width, height))
    lens_values = [_usd_attr(prim, lens_prefix + key) for key in ("fx", "fy", "cx", "cy")]
    if all(value is not None for value in lens_values) and lens_size[0] > 0 and lens_size[1] > 0:
        fx, fy, cx, cy = (float(value) for value in lens_values)
        scale_x = float(width) / lens_size[0]
        scale_y = float(height) / lens_size[1]
        fx, fy, cx, cy = fx * scale_x, fy * scale_y, cx * scale_x, cy * scale_y
        intrinsic_source = "omni:lensdistortion:opencvPinhole"
    else:
        # UsdGeom camera apertures and focal length use the same arbitrary
        # physical unit, so their ratios produce focal length in pixels.
        focal = float(_usd_attr(prim, "focalLength"))
        aperture_x = float(_usd_attr(prim, "horizontalAperture"))
        aperture_y = float(_usd_attr(prim, "verticalAperture"))
        offset_x = float(_usd_attr(prim, "horizontalApertureOffset", 0.0))
        offset_y = float(_usd_attr(prim, "verticalApertureOffset", 0.0))
        fx = focal / aperture_x * float(width)
        fy = focal / aperture_y * float(height)
        # These signs follow the USD-camera (+Y up, looks down -Z) to OpenCV
        # image convention (+v down) projection used by Hydra/Replicator.
        cx = float(width) * 0.5 - offset_x / aperture_x * float(width)
        cy = float(height) * 0.5 + offset_y / aperture_y * float(height)
        lens_size = (float(width), float(height))
        intrinsic_source = "UsdGeom.Camera focalLength/aperture"

    distortion_names = ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")
    distortion = []
    distortion_order = []
    for name in distortion_names:
        value = _usd_attr(prim, lens_prefix + name)
        if value is not None:
            distortion_order.append(name)
            distortion.append(float(value))

    # Gf.Matrix4d follows USD's row-vector convention, including translation
    # in the last row. Transpose it into the conventional column-vector form
    # exposed by this API. This is the transform from the USD camera frame to
    # its immediate parent, not a changing world pose.
    xformable = UsdGeom.Xformable(prim)
    local_gf = xformable.GetLocalTransformation()
    t_parent_camera = np.asarray(
        [[float(local_gf[row][col]) for col in range(4)] for row in range(4)],
        dtype=float,
    ).T
    # Coordinate conversion for a consumer that wants the same transform from
    # an OpenCV optical frame: p_usd = diag(1,-1,-1) @ p_opencv.
    t_usd_camera_from_opencv = np.diag([1.0, -1.0, -1.0, 1.0])
    t_parent_camera_opencv = t_parent_camera @ t_usd_camera_from_opencv
    meters_per_unit = float(UsdGeom.GetStageMetersPerUnit(stage))

    return {
        "id": spec["id"],
        "label": spec["label"],
        "position": spec["position"],
        "resolution": {"width": int(width), "height": int(height)},
        "intrinsics": {
            "model": "pinhole",
            "K": [
                [fx, 0.0, cx],
                [0.0, fy, cy],
                [0.0, 0.0, 1.0],
            ],
            "fx_px": fx,
            "fy_px": fy,
            "cx_px": cx,
            "cy_px": cy,
            "source": intrinsic_source,
            "source_resolution": {
                "width": int(round(lens_size[0])),
                "height": int(round(lens_size[1])),
            },
            "pixel_convention": (
                "OpenCV image coordinates: u right, v down, origin at the upper-left; "
                "K maps +X right, +Y down, +Z forward camera coordinates to pixels"
            ),
        },
        "distortion": {
            "model": str(_usd_attr(prim, "omni:lensdistortion:model", "none")),
            "coefficient_order": distortion_order,
            "coefficients": distortion,
            "applies_at_resolution": {"width": int(width), "height": int(height)},
        },
        "extrinsics": {
            "parent_prim_path": str(prim.GetParent().GetPath()),
            "T_parent_camera": t_parent_camera.tolist(),
            "camera_frame": "USD camera local frame: +X right, +Y up, view direction -Z",
            "T_parent_camera_opencv": t_parent_camera_opencv.tolist(),
            "opencv_camera_frame": "+X right, +Y down, +Z forward",
            "matrix_convention": (
                "4x4 row-major JSON arrays acting on column vectors: "
                "p_parent = T_parent_camera @ p_camera"
            ),
            "translation_unit": "USD stage unit",
            "stage_meters_per_unit": meters_per_unit,
            "source": "UsdGeom.Xformable.GetLocalTransformation() at default time",
            "resets_xform_stack": bool(xformable.GetResetXformStack()),
        },
        "usd": {
            "prim_path": spec["prim_path"],
            "parent_prim_path": str(prim.GetParent().GetPath()),
            "type_name": prim.GetTypeName(),
            "authored_render_product_path": spec["render_product"],
            "attributes": usd_attributes,
        },
    }


class _CameraHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def _send(self, status: int, payload: bytes) -> None:
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self) -> None:  # noqa: N802 - BaseHTTPRequestHandler API
        source = self.server.camera_source
        path = urlsplit(self.path).path
        if path == "/v1/frames":
            payload = source.frames_payload()
            if payload is None:
                self._send(503, source.health_payload())
            else:
                self._send(200, payload)
        elif path.rstrip("/") == "/v1/calibration":
            payload = source.calibration_payload()
            if payload is None:
                self._send(503, b'{"ok":false,"error":"calibration unavailable"}')
            else:
                self._send(200, payload)
        elif path.startswith("/v1/calibration/"):
            camera_id = path[len("/v1/calibration/"):].strip("/")
            payload = source.calibration_payload(camera_id)
            if payload is None:
                self._send(404, b'{"ok":false,"error":"camera calibration not found"}')
            else:
                self._send(200, payload)
        elif path in ("/", "/health", "/v1/health"):
            self._send(200, source.health_payload())
        else:
            self._send(404, b'{"ok":false,"error":"not found"}')

    def log_message(self, _format, *_args) -> None:
        return


class IsaacCameraSource:
    """Capture/cache/server lifecycle owned by the Isaac simulation thread."""

    def __init__(self, bind_ip="127.0.0.1", port=8765, fps=15.0, jpeg_quality=90,
                 usd_path=None, scene=None, environment_usd=None):
        if not 1.0 <= float(fps) <= 60.0:
            raise ValueError("camera fps must be in [1, 60]")
        if not 1 <= int(port) <= 65535:
            raise ValueError("camera port must be in [1, 65535]")
        self.bind_ip = str(bind_ip)
        self.port = int(port)
        self.fps = float(fps)
        self.jpeg_quality = max(30, min(100, int(jpeg_quality)))
        self.usd_path = None if usd_path is None else str(usd_path)
        self.scene = None if scene is None else str(scene)
        self.environment_usd = None if environment_usd is None else str(environment_usd)
        self._period_us = int(round(1_000_000.0 / self.fps))
        self._next_capture_us = 0
        self._frame_index = 0
        self._annotators = []
        self._lock = threading.Lock()
        self._payload = None
        self._last_cap_us = 0
        self._last_error = "warming up"
        self._httpd = None
        self._server_thread = None
        self._rep = None
        self._last_warmup_log_us = 0
        self._calibration_payload = None
        self._camera_calibration_payloads = {}

    def _read_calibration(self, stage) -> None:
        from pxr import UsdGeom

        cameras = []
        for spec in CAMERA_SPECS:
            try:
                cameras.append(_camera_calibration(stage, spec))
            except Exception as exc:
                log.exception("could not read calibration for camera %s", spec["id"])
                cameras.append({
                    "id": spec["id"],
                    "label": spec["label"],
                    "position": spec["position"],
                    "usd": {"prim_path": spec["prim_path"]},
                    "error": str(exc),
                })

        root_layer = stage.GetRootLayer()
        root_real_path = getattr(root_layer, "realPath", "") or None
        source_path = self.usd_path or root_real_path or root_layer.identifier
        response = {
            "ok": not any("error" in camera for camera in cameras),
            "version": 1,
            "schema": "tianji.isaac.camera_calibration.v1",
            "source": "isaacsim",
            "capture": {
                "fps": self.fps,
                "jpeg_quality": self.jpeg_quality,
                "synchronized_frame_set": True,
            },
            "scene": {
                "name": self.scene,
                "environment_usd": self.environment_usd,
            },
            "usd_stage": {
                "root_layer_identifier": str(root_layer.identifier),
                "root_layer_real_path": root_real_path,
                "source_asset": _file_identity(source_path),
                "meters_per_unit": float(UsdGeom.GetStageMetersPerUnit(stage)),
                "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
            },
            "cameras": cameras,
        }
        self._calibration_payload = json.dumps(response, separators=(",", ":")).encode("utf-8")
        self._camera_calibration_payloads = {
            camera["id"]: json.dumps(
                {
                    "ok": "error" not in camera,
                    "version": response["version"],
                    "schema": response["schema"],
                    "source": response["source"],
                    "capture": response["capture"],
                    "scene": response["scene"],
                    "usd_stage": response["usd_stage"],
                    "camera": camera,
                },
                separators=(",", ":"),
            ).encode("utf-8")
            for camera in cameras
        }

    def start(self) -> None:
        """Attach annotators and bind the HTTP endpoint. Call after sim.reset()."""
        import omni.usd
        import omni.replicator.core as rep

        try:
            # World.step drives physics; camera acquisition is requested explicitly
            # at camera FPS below so Replicator does not render on every timeline tick.
            rep.orchestrator.set_capture_on_play(False)
            self._rep = rep
            stage = omni.usd.get_context().get_stage()
            if stage is None:
                raise RuntimeError("no composed USD stage is open")
            self._read_calibration(stage)
            for spec in CAMERA_SPECS:
                # The USD-authored RenderProducts are useful in the GUI but do
                # not acquire an AOV when attached from standalone Replicator in
                # Isaac 6.0. Create a transient product from the same calibrated
                # camera prim; this does not change the camera transform/lens.
                rp = rep.create.render_product(
                    spec["prim_path"], resolution=(RENDER_WIDTH, RENDER_HEIGHT),
                    name=f"TianjiCollector_{spec['id']}",
                )
                try:
                    ann = rep.AnnotatorRegistry.get_annotator("rgb", device="cpu")
                    ann.attach(rp)
                except Exception:
                    # The tuple is appended only after attach succeeds, so clean up
                    # this local product explicitly on a partial startup failure.
                    rp.destroy()
                    raise
                self._annotators.append((spec, ann, rp))
            httpd = _CameraHTTPServer((self.bind_ip, self.port), _Handler)
            httpd.camera_source = self
            self._httpd = httpd
            self._server_thread = threading.Thread(
                target=httpd.serve_forever, name="isaac-camera-http", daemon=True
            )
            self._server_thread.start()
        except Exception:
            self.stop()
            raise
        log.info(
            "Isaac RGB cameras: %d streams at %dx%d %.1f fps -> http://%s:%d/v1/frames "
            "(calibration: /v1/calibration)",
            len(self._annotators), RENDER_WIDTH, RENDER_HEIGHT, self.fps,
            self.bind_ip, self.port,
        )

    def maybe_capture(self, force=False) -> bool:
        """Cache one synchronized set after a completed rendered sim step."""
        due_us = mono_us()
        if not force and self._next_capture_us and due_us < self._next_capture_us:
            return False
        self._next_capture_us = due_us + self._period_us
        try:
            # A normal World render does not update Replicator annotators when
            # capture_on_play is disabled. Trigger one zero-delta render explicitly.
            self._rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
            now = mono_us()
            cameras = []
            for spec, ann, _rp in self._annotators:
                rgb = _rgb_array(ann.get_data())
                jpeg = _jpeg(rgb, self.jpeg_quality)
                cameras.append({
                    "id": spec["id"],
                    "label": spec["label"],
                    "position": spec["position"],
                    "cap_us": now,
                    "width": int(rgb.shape[1]),
                    "height": int(rgb.shape[0]),
                    "frame_index": self._frame_index,
                    "jpeg_b64": base64.b64encode(jpeg).decode("ascii"),
                })
            payload = json.dumps(
                {
                    "ok": True,
                    "version": 1,
                    "source": "isaacsim",
                    "grab_us": now,
                    "cameras": cameras,
                },
                separators=(",", ":"),
            ).encode("utf-8")
            with self._lock:
                self._payload = payload
                self._last_cap_us = now
                self._last_error = ""
                self._frame_index += 1
            return True
        except Exception as exc:
            with self._lock:
                self._last_error = str(exc)
            if self._frame_index == 0:
                now = mono_us()
                if now - self._last_warmup_log_us > 5_000_000:
                    log.info("Isaac cameras warming up: %s", exc)
                    self._last_warmup_log_us = now
            else:
                log.warning("Isaac camera capture failed: %s", exc)
            return False

    def frames_payload(self) -> bytes | None:
        with self._lock:
            return self._payload

    def calibration_payload(self, camera_id=None) -> bytes | None:
        if camera_id is None:
            return self._calibration_payload
        return self._camera_calibration_payloads.get(str(camera_id))

    def health_payload(self) -> bytes:
        now = mono_us()
        with self._lock:
            ready = self._payload is not None
            cap = self._last_cap_us
            err = self._last_error
            idx = self._frame_index
        return json.dumps(
            {
                "ok": ready,
                "source": "isaacsim",
                "ready": ready,
                "streams": len(CAMERA_SPECS),
                "fps": self.fps,
                "frame_index": max(0, idx - 1),
                "age_ms": None if not cap else round((now - cap) / 1000.0, 1),
                "error": err,
            },
            separators=(",", ":"),
        ).encode("utf-8")

    def stop(self) -> None:
        httpd, self._httpd = self._httpd, None
        if httpd is not None:
            httpd.shutdown()
            httpd.server_close()
        if self._server_thread is not None:
            self._server_thread.join(timeout=2.0)
            self._server_thread = None
        for _spec, ann, rp in self._annotators:
            try:
                ann.detach()
            except Exception:
                pass
            try:
                rp.destroy()
            except Exception:
                pass
        self._annotators = []
        self._rep = None
        self._calibration_payload = None
        self._camera_calibration_payloads = {}
