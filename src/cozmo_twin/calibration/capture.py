"""guided capture of calibration views, then the final empty-L shot"""

from pathlib import Path

import cv2
import numpy as np

from cozmo_twin.capture.sources import open_camera
from cozmo_twin.config import Board, load_board

WINDOW = "twin calibrate capture"
MIN_MOVE_PX = 20.0  # mean corner movement needed to count as a new view


def find_faces(gray: np.ndarray, board: Board) -> list[np.ndarray]:
    """corners of each face found, top of the image first (wall, then floor)."""
    work, found = gray.copy(), []
    for face in (board.wall, board.floor):
        ok, corners = cv2.findChessboardCornersSB(work, face.inner_corners)
        if not ok:
            break
        corners = corners.reshape(-1, 2)
        found.append(corners)
        # paint this face out (a bit past its outer squares) so the next search finds the other
        center = corners.mean(axis=0)
        hull = cv2.convexHull((center + (corners - center) * 1.35).astype(np.int32))
        cv2.fillConvexPoly(work, hull, 128)
    return sorted(found, key=lambda c: c[:, 1].mean())


def movement(a: list[np.ndarray], b: list[np.ndarray]) -> float:
    """mean corner distance between two views, ignoring corner ordering."""
    p, q = np.concatenate(a), np.concatenate(b)
    distances = np.linalg.norm(p[:, None] - q[None], axis=2)
    nearest = distances.min(axis=1).mean()
    shift = np.linalg.norm(p.mean(axis=0) - q.mean(axis=0))
    return float(max(nearest, shift))


def _banner(view: np.ndarray, lines: list[str]) -> None:
    for row, text in enumerate(lines):
        (width, height), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 1)
        y = 30 + row * 34
        cv2.rectangle(view, (4, y - height - 6), (16 + width, y + base + 2), (0, 0, 0), -1)
        cv2.putText(view, text, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 1)


def run(
    config_dir: str | None = None,
    out: Path = Path("data"),
    views: int = 10,
    index: int = 0,
    backend: str = "dshow",
    flip: bool = False,
) -> None:
    board = load_board(config_dir)
    view_dir = out / "calib"
    empty_path = out / "session" / "empty_L.png"
    view_dir.mkdir(parents=True, exist_ok=True)
    empty_path.parent.mkdir(parents=True, exist_ok=True)

    taken = []  # (path, faces)
    for path in sorted(view_dir.glob("view_*.png")):
        faces = find_faces(cv2.imread(str(path), cv2.IMREAD_GRAYSCALE), board)
        taken.append((path, faces))
    if taken:
        print(f"resuming: {len(taken)} views already in {view_dir}")

    cap = open_camera(index, backend)
    cv2.namedWindow(WINDOW, cv2.WINDOW_NORMAL)
    message, tick, faces = "", 0, []

    while True:
        ok, frame = cap.read()
        if not ok:
            raise SystemExit("camera stopped returning frames")
        if flip:
            frame = cv2.flip(frame, 1)
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        if tick % 10 == 0:  # detection is too slow to run on every frame
            faces = find_faces(gray, board)
        tick += 1

        view = frame.copy()
        for corners in faces:
            for x, y in corners:
                cv2.circle(view, (int(x), int(y)), 4, (0, 255, 0), 1)
        if len(taken) < views:
            task = f"view {len(taken) + 1} of {views}: move the L, hold still, press s"
        else:
            task = "FINAL: put the L where you will track, no robot, press s"
        keys = "s take | u undo | d driver | q quit"
        _banner(view, [task, f"faces found: {len(faces)} of 2", message or keys])
        cv2.imshow(WINDOW, view)

        key = cv2.waitKey(1) & 0xFF
        if key in (ord("q"), 27):
            break
        if key == ord("d"):
            cap.set(cv2.CAP_PROP_SETTINGS, 1)
        elif key == ord("u") and taken:
            path, _ = taken.pop()
            path.unlink()
            message = f"removed {path.name}"
        elif key == ord("s"):
            faces = find_faces(gray, board)
            if len(faces) < 2:
                message = "not saved: both faces must be fully visible"
            elif len(taken) >= views:
                cv2.imwrite(str(empty_path), frame)
                print(f"saved {empty_path}\ndone. leave the camera and the L where they are.")
                break
            elif any(f and movement(faces, f) < MIN_MOVE_PX for _, f in taken):
                message = "not saved: too close to an earlier view, move the L more"
            else:
                number = 1 + max((int(p.stem.split("_")[1]) for p, _ in taken), default=0)
                path = view_dir / f"view_{number:02d}.png"
                cv2.imwrite(str(path), frame)
                taken.append((path, faces))
                message = f"saved {path.name}"
                print(f"saved {path}")

    cap.release()
    cv2.destroyAllWindows()
