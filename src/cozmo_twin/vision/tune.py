"""interactive color tuning on the camera or saved images"""

import time
import tomllib
from pathlib import Path

import cv2
import numpy as np

from cozmo_twin.capture.sources import list_images, open_camera
from cozmo_twin.config import DEFAULT_CONFIG_DIR
from cozmo_twin.vision.markers import color_mask, find_blobs, to_hsv

VIEW, CONTROLS = "twin tune", "controls"
DRAW = {"pink": (180, 0, 255), "green": (0, 200, 0), "yellow": (0, 220, 255)}
# trackbar label -> (maximum, scale from config value to slider position)
SLIDERS = {
    "hue low": (359, 1),
    "hue high": (359, 1),
    "min sat %": (100, 100),
    "min val %": (100, 100),
    "min area": (3000, 1),
    "max area": (20000, 1),
}
HELP = "1-3 color | click set color | right-click widen | m mask | space freeze | s save | w snapshot | d driver | q quit"


def save_colors(path: Path, colors: dict, blob: dict) -> None:
    lines = ["# Written by `twin tune` (press s). hue in degrees, saturation and value 0..1.", ""]
    lines += ["[blob]"] + [f"{k} = {v}" for k, v in blob.items()]
    for name, c in colors.items():
        lines += ["", f"[{name}]", f"hue = [{c['hue'][0]}, {c['hue'][1]}]"]
        lines += [f"{k} = {c[k]:.2f}" for k in ("min_saturation", "min_value")]
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def sample_color(hsv: np.ndarray, x: int, y: int) -> dict:
    """ranges around the median of a small patch."""
    patch = hsv[max(y - 4, 0) : y + 5, max(x - 4, 0) : x + 5].reshape(-1, 3)
    angles = np.radians(patch[:, 0])
    hue = np.degrees(np.arctan2(np.sin(angles).mean(), np.cos(angles).mean())) % 360
    sat, val = np.median(patch[:, 1:], axis=0)
    return {
        "hue": [round(hue - 12) % 360, round(hue + 12) % 360],
        "min_saturation": round(float(sat) * 0.7, 2),
        "min_value": round(float(val) * 0.65, 2),
    }


def widen_color(color: dict, sample: dict) -> dict:
    """stretch the ranges just enough to also cover another sampled spot."""
    low, high = color["hue"]
    a, b = sample["hue"]
    hue = (a + (b - a) % 360 / 2) % 360  # middle of the sampled range
    width, offset = (high - low) % 360, (hue - low) % 360
    if offset > width - 4:
        if offset - width < 360 - offset:
            high = round(hue + 4) % 360
        else:
            low = round(hue - 4) % 360
    elif offset < 4:
        low = round(hue - 4) % 360
    floors = {k: min(color[k], sample[k]) for k in ("min_saturation", "min_value")}
    return {"hue": [low, high], **floors}


def _set_sliders(color: dict, blob: dict) -> None:
    values = [*color["hue"], color["min_saturation"], color["min_value"]]
    values += [blob["min_area_px"], blob["max_area_px"]]
    for (label, (maximum, scale)), value in zip(SLIDERS.items(), values, strict=True):
        cv2.setTrackbarPos(label, CONTROLS, min(round(value * scale), maximum))


def _read_sliders(color: dict, blob: dict) -> None:
    v = {label: cv2.getTrackbarPos(label, CONTROLS) for label in SLIDERS}
    color["hue"] = [v["hue low"], v["hue high"]]
    color["min_saturation"] = v["min sat %"] / 100
    color["min_value"] = v["min val %"] / 100
    blob["min_area_px"], blob["max_area_px"] = v["min area"], v["max area"]


def run(
    config_dir: str | None = None,
    input_path: Path | None = None,
    index: int = 0,
    backend: str = "dshow",
    flip: bool = False,
) -> None:
    path = Path(config_dir or DEFAULT_CONFIG_DIR) / "colors.toml"
    with path.open("rb") as f:
        colors = tomllib.load(f)
    blob = colors.pop("blob")
    names = list(colors)

    files = list_images(input_path) if input_path else []
    cap = None if files else open_camera(index, backend)

    cv2.namedWindow(VIEW, cv2.WINDOW_NORMAL)
    cv2.namedWindow(CONTROLS, cv2.WINDOW_NORMAL)
    for label, (maximum, _) in SLIDERS.items():
        cv2.createTrackbar(label, CONTROLS, 0, maximum, lambda _: None)

    state = {"selected": 0, "click": None}

    def on_mouse(event, x, y, *_):
        if event == cv2.EVENT_LBUTTONDOWN:
            state["click"] = (x, y, False)
        elif event == cv2.EVENT_RBUTTONDOWN:
            state["click"] = (x, y, True)

    cv2.setMouseCallback(VIEW, on_mouse)
    _set_sliders(colors[names[0]], blob)
    print(HELP + ("\nn / p: next / previous image" if files else ""))

    frame, image_no, frozen, show_mask = None, 0, False, False
    while True:
        if files:
            frame = cv2.imread(str(files[image_no]))
        elif not frozen:
            ok, frame = cap.read()
            if not ok:
                raise SystemExit("camera stopped returning frames")
        shown = cv2.flip(frame, 1) if flip else frame
        hsv = to_hsv(shown)
        name = names[state["selected"]]

        if state["click"]:
            x, y, widen = state["click"]
            state["click"] = None
            if 0 <= x < hsv.shape[1] and 0 <= y < hsv.shape[0]:
                sample = sample_color(hsv, x, y)
                colors[name] = widen_color(colors[name], sample) if widen else sample
                _set_sliders(colors[name], blob)
        _read_sliders(colors[name], blob)

        view = shown.copy()
        if show_mask:
            view = cv2.cvtColor(color_mask(hsv, colors[name]), cv2.COLOR_GRAY2BGR)
        counts = []
        for n in names:
            blobs = find_blobs(color_mask(hsv, colors[n]), n, blob)
            counts.append(f"{n} {len(blobs)}")
            for b in blobs:
                center = (int(b.x), int(b.y))
                radius = int(np.sqrt(b.area / np.pi)) + 4
                cv2.circle(view, center, radius, DRAW.get(n, (255, 255, 255)), 2)
                cv2.drawMarker(view, center, (0, 0, 0), cv2.MARKER_CROSS, 10, 1)
        status = f"tuning: {name}   found: {', '.join(counts)}"
        (width, height), base = cv2.getTextSize(status, cv2.FONT_HERSHEY_SIMPLEX, 0.8, 1)
        cv2.rectangle(view, (4, 24 - height), (16 + width, 36 + base), (0, 0, 0), -1)
        cv2.putText(view, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 1)
        cv2.imshow(VIEW, view)

        key = cv2.waitKey(30) & 0xFF
        if key in (ord("q"), 27):
            break
        if ord("1") <= key < ord("1") + len(names):
            state["selected"] = key - ord("1")
            _set_sliders(colors[names[state["selected"]]], blob)
        elif key == ord("m"):
            show_mask = not show_mask
        elif key == ord(" "):
            frozen = not frozen
        elif key == ord("s"):
            save_colors(path, colors, blob)
            print(f"saved {path}")
        elif key == ord("w"):
            out = Path("data/captures") / f"{time.strftime('%Y%m%d_%H%M%S')}.png"
            out.parent.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out), shown)
            print(f"wrote {out}")
        elif key == ord("d") and cap:
            cap.set(cv2.CAP_PROP_SETTINGS, 1)
        elif files and key in (ord("n"), ord("p")):
            image_no = (image_no + (1 if key == ord("n") else -1)) % len(files)

    if cap:
        cap.release()
    cv2.destroyAllWindows()
