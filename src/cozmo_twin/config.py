"""load and validate config TOML files"""

import tomllib
from dataclasses import dataclass
from pathlib import Path

# `uv sync` installs
DEFAULT_CONFIG_DIR = Path(__file__).resolve().parents[2] / "config"


class ConfigError(ValueError):
    """a config file is missing a value or holds an impossible one."""


@dataclass(frozen=True)
class Face:
    """one printed sheet of the platform. Lengths in mm."""

    name: str
    sheet_width_mm: float
    sheet_height_mm: float
    squares_x: int
    squares_y: int
    square_mm: float  # nominal, for printing
    square_x_mm: float  # measured if given, else nominal
    square_y_mm: float

    @property
    def inner_corners(self) -> tuple[int, int]:
        return self.squares_x - 1, self.squares_y - 1

    @property
    def margin_x_mm(self) -> float:
        """sheet edge to pattern edge; the pattern is centred on the sheet."""
        return (self.sheet_width_mm - self.squares_x * self.square_mm) / 2

    @property
    def margin_y_mm(self) -> float:
        return (self.sheet_height_mm - self.squares_y * self.square_mm) / 2


@dataclass(frozen=True)
class Board:
    floor: Face
    wall: Face
    wall_plane_y_mm: float
    wall_bottom_z_mm: float
    wall_x_offset_mm: float = 0.0  # sideways shift relative to the floor sheet
    wall_yaw_deg: float = 0.0  # positive: right end farther back
    wall_lean_deg: float = 0.0  # positive: top leans back


@dataclass(frozen=True)
class Marker:
    name: str
    pos: tuple[float, float, float]
    color: str


@dataclass(frozen=True)
class Robot:
    plate_height_mm: float
    markers: tuple[Marker, ...]
    plate_to_body: dict[str, float]
    size_mm: tuple[float, float, float] | None = None  # length, width, height (display only)


def _read(name: str, config_dir: Path | str | None) -> dict:
    path = Path(config_dir or DEFAULT_CONFIG_DIR) / name
    if not path.is_file():
        raise ConfigError(f"config file not found: {path}")
    with path.open("rb") as f:
        return tomllib.load(f)


def _face(name: str, data: dict) -> Face:
    table = data[name]
    sheet = data["sheet"] | table  # a face may override width_mm / height_mm
    nominal = float(table["square_mm"])
    face = Face(
        name=name,
        sheet_width_mm=float(sheet["width_mm"]),
        sheet_height_mm=float(sheet["height_mm"]),
        squares_x=int(table["squares_x"]),
        squares_y=int(table["squares_y"]),
        square_mm=nominal,
        square_x_mm=float(table.get("measured_x_mm", nominal)),
        square_y_mm=float(table.get("measured_y_mm", nominal)),
    )
    if min(face.square_mm, face.square_x_mm, face.square_y_mm) <= 0:
        raise ConfigError(f"[{name}] square sizes must be positive")
    cols, rows = face.inner_corners
    if cols < 2 or rows < 2 or cols % 2 == rows % 2:
        raise ConfigError(f"[{name}] inner corners must be odd x even, got {cols} x {rows}")
    if face.margin_x_mm < 0 or face.margin_y_mm < 0:
        raise ConfigError(f"[{name}] pattern is larger than the sheet")
    return face


def load_board(config_dir: Path | str | None = None) -> Board:
    data = _read("board.toml", config_dir)
    try:
        return Board(
            floor=_face("floor", data),
            wall=_face("wall", data),
            wall_plane_y_mm=float(data["wall"]["plane_y_mm"]),
            wall_bottom_z_mm=float(data["wall"]["bottom_z_mm"]),
            wall_x_offset_mm=float(data["wall"].get("x_offset_mm", 0.0)),
            wall_yaw_deg=float(data["wall"].get("yaw_deg", 0.0)),
            wall_lean_deg=float(data["wall"].get("lean_deg", 0.0)),
        )
    except KeyError as e:
        raise ConfigError(f"board.toml: missing {e}") from e


def _size(table: dict | None) -> tuple[float, float, float] | None:
    if not table:
        return None
    return float(table["length_mm"]), float(table["width_mm"]), float(table["height_mm"])


def load_robot(config_dir: Path | str | None = None) -> Robot:
    data = _read("robot.toml", config_dir)
    try:
        markers = tuple(
            Marker(m["name"], tuple(map(float, m["pos"])), str(m["color"])) for m in data["markers"]
        )
        robot = Robot(
            plate_height_mm=float(data["plate"]["height_mm"]),
            markers=markers,
            plate_to_body={k: float(v) for k, v in data["plate_to_body"].items()},
            size_mm=_size(data.get("size")),
        )
    except KeyError as e:
        raise ConfigError(f"robot.toml: missing {e}") from e
    if len(markers) < 4:
        raise ConfigError("robot.toml: need at least 4 markers")
    if len({m.name for m in markers}) != len(markers):
        raise ConfigError("robot.toml: marker names must be unique")
    if any(len(m.pos) != 3 for m in markers):
        raise ConfigError("robot.toml: pos needs 3 values")
    return robot


def load_tracking(config_dir: Path | str | None = None) -> dict:
    return _read("tracking.toml", config_dir)
