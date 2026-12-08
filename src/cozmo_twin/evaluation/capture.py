"""guided capture of the validation shots: one image per truth-csv row, named after the row"""

from pathlib import Path

import cv2

from cozmo_twin.calibration.capture import _banner
from cozmo_twin.capture.sources import open_camera
from cozmo_twin.evaluation.validate import (
    IMAGE_SUFFIXES,
    Truth,
    corner_label,
    find_image,
    read_truth,
)

WINDOW = "twin validate capture"


def heading_text(yaw_deg: float) -> str:
    names = {0: "right (+X)", 90: "toward the wall", 180: "left", -90: "toward the camera"}
    yaw = round((yaw_deg + 180) % 360 - 180, 1)
    if yaw == -180:
        yaw = 180
    return f"front {names.get(yaw, f'{yaw:g} deg')}"


def next_missing(rows: list[Truth], images: Path, start: int) -> int:
    """index of the first row from `start` (wrapping) with no image yet; `start` if all are done."""
    for k in range(len(rows)):
        i = (start + k) % len(rows)
        if find_image(images, rows[i].name) is None:
            return i
    return start % len(rows)


def save_shot(images: Path, name: str, frame) -> Path:
    """write images/<name>.png, replacing an earlier shot of any image type."""
    for suffix in IMAGE_SUFFIXES:
        (images / f"{name}{suffix}").unlink(missing_ok=True)
    path = images / f"{name}.png"
    cv2.imwrite(str(path), frame)
    return path


def run(
    truth_path: Path,
    images: Path,
    calib: Path,
    config_dir: str | None = None,
    index: int = 0,
    backend: str = "dshow",
    flip: bool = False,
) -> None:
    from cozmo_twin.tracking.track import Tracker

    rows = read_truth(truth_path)
    tracker = Tracker(calib, config_dir)  # only to count the dots it can see
    board = tracker.board
    images.mkdir(parents=True, exist_ok=True)
    i = next_missing(rows, images, 0)
    cap = open_camera(index, backend)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    message, tick, counts = "", 0, {}

    while True:
        ok, frame = cap.read()
        if not ok:
            raise SystemExit("camera stopped returning frames")
        if flip:
            frame = cv2.flip(frame, 1)
        size_ok = frame.shape[1::-1] == tracker.size
        if size_ok and tick % 3 == 0:
            counts = {k: len(v) for k, v in tracker.find_blobs(frame).items()}
        tick += 1

        t = rows[i]
        done = sum(find_image(images, r.name) is not None for r in rows)
        have = find_image(images, t.name) is not None
        seen = sum(counts.values())
        dots = " ".join(f"{k} {n}" for k, n in counts.items()) or "none"
        view = frame.copy()
        _banner(view, [
            f"{i + 1}/{len(rows)}  {t.name} [{t.group}]" + ("  (taken, s retakes)" if have else ""),
            f"centre on {corner_label(board, t.x, t.y)}, {heading_text(t.yaw_deg)}",
            f"x {t.x:.1f}  y {t.y:.1f}  yaw {t.yaw_deg:g}   |   dots seen: {dots}"
            + ("" if seen >= tracker.min_dots else f"  (need {tracker.min_dots}+)"),
            message or f"{done}/{len(rows)} taken   s save | n p next/prev | d driver | q quit",
        ])
        if not size_ok:
            text = (f"camera gives {frame.shape[1]}x{frame.shape[0]}, calibration is "
                    f"{tracker.size[0]}x{tracker.size[1]}")
            _banner(view[150:], [text])
        cv2.imshow(WINDOW, view)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("d"):
            cap.set(cv2.CAP_PROP_SETTINGS, 1)
        elif key == ord("n"):
            i, message = (i + 1) % len(rows), ""
        elif key == ord("p"):
            i, message = (i - 1) % len(rows), ""
        elif key == ord("s"):
            if not size_ok:
                message = "not saved: wrong camera resolution"
                continue
            path = save_shot(images, t.name, frame)
            print(f"saved {path}")
            done += not have
            if done == len(rows):
                message = f"all {len(rows)} taken. q to quit, then: twin validate run"
            else:
                i, message = next_missing(rows, images, i + 1), f"saved {path.name}"

    cap.release()
    cv2.destroyAllWindows()
    left = [r.name for r in rows if find_image(images, r.name) is None]
    print(f"{len(rows) - len(left)}/{len(rows)} shots in {images}" + (f"; missing {len(left)}" if left else ""))
