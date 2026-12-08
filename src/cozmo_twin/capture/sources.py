"""frame sources"""

from pathlib import Path

import cv2

BACKENDS = {"dshow": cv2.CAP_DSHOW, "msmf": cv2.CAP_MSMF, "any": cv2.CAP_ANY}
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png", ".bmp"}


def open_camera(index: int = 0, backend: str = "dshow", width: int = 1280, height: int = 720):
    cap = cv2.VideoCapture(index, BACKENDS[backend])
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    if not cap.isOpened():
        raise SystemExit(f"could not open camera {index} ({backend}); try --index or --backend")
    return cap


def list_images(path: Path) -> list[Path]:
    if path.is_file():
        return [path]
    files = sorted(p for p in path.glob("*") if p.suffix.lower() in IMAGE_SUFFIXES)
    if not files:
        raise SystemExit(f"no images in {path}")
    return files
