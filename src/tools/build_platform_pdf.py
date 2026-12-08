"""Write the printable checkerboard sheets for the L platform, from config/board.toml.

One face per page, drawn at true size. No dependencies beyond the package itself.
"""

import argparse
from pathlib import Path

import numpy as np

from cozmo_twin.config import Face, load_board, load_robot

PT_PER_MM = 72 / 25.4
PAPERS_MM = {"letter": (279.4, 215.9), "a4": (297.0, 210.0)}  # landscape
SCALE_BAR_MM = 100.0
PRINTER_MARGIN_MM = 6.0  # basic printers cannot print to the edge
TITLES = {
    "floor": ("FLOOR", "top edge of this sheet = back, against the wall"),
    "wall": ("BACK WALL", "bottom edge of this sheet = down, meeting the floor"),
}


def _n(mm: float) -> str:
    return f"{mm * PT_PER_MM:.3f}"


def _rect(x, y, w, h) -> str:
    return f"{_n(x)} {_n(y)} {_n(w)} {_n(h)} re"


def _line(x0, y0, x1, y1) -> str:
    return f"{_n(x0)} {_n(y0)} m {_n(x1)} {_n(y1)} l S"


def _text(x, y, size_pt, text) -> str:
    safe = text.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
    return f"BT /F1 {size_pt} Tf {_n(x)} {_n(y)} Td ({safe}) Tj ET"


def page_content(face: Face, paper: tuple[float, float]) -> str:
    pw, ph = paper
    w, h, s = face.sheet_width_mm, face.sheet_height_mm, face.square_mm
    if w + 20 > pw or h + 50 > ph:
        raise SystemExit(f"{face.name} sheet ({w} x {h} mm) does not fit on the paper")
    x0, y0 = (pw - w) / 2, (ph - h) / 2
    ops = ["0 g 0 G"]

    # Squares: lower-left is black.
    for j in range(face.squares_y):
        for i in range(face.squares_x):
            if (i + j) % 2 == 0:
                x = x0 + face.margin_x_mm + i * s
                y = y0 + face.margin_y_mm + j * s
                ops.append(_rect(x, y, s, s) + " f")

    # Cut outline and crop marks.
    ops.append("0.5 G 0.3 w " + _rect(x0, y0, w, h) + " S 0 G")
    for x, dx in ((x0, -1), (x0 + w, 1)):
        for y, dy in ((y0, -1), (y0 + h, 1)):
            ops.append(_line(x + dx * 2, y, x + dx * 8, y))
            ops.append(_line(x, y + dy * 2, x, y + dy * 8))

    # Labels and scale bar sit outside the cut line, so they are trimmed away.
    title, hint = TITLES[face.name]
    ops.append(_text(x0, y0 + h + 15, 14, title))
    ops.append(_text(x0, y0 + h + 10, 9, f"{hint}. Cut on the outline ({w:g} x {h:g} mm)."))
    bar_y = y0 - 14
    ops.append("0.8 w " + _line(x0, bar_y, x0 + SCALE_BAR_MM, bar_y))
    for x in (x0, x0 + SCALE_BAR_MM):
        ops.append(_line(x, bar_y - 2, x, bar_y + 2))
    ops.append(
        _text(x0, bar_y - 6, 9, f"Print at 100% / actual size. This bar must measure "
                                f"{SCALE_BAR_MM:g} mm. Squares: {s:g} mm.")
    )
    return "\n".join(ops)


def full_page_content(square: float, paper: tuple[float, float]) -> str:
    """As many whole squares as fit, centred, keeping inner corners odd x even."""
    pw, ph = paper
    nx, ny = (int((side - 2 * PRINTER_MARGIN_MM) // square) for side in paper)
    if nx % 2 == ny % 2:
        ny -= 1
    x0, y0 = (pw - nx * square) / 2, (ph - ny * square) / 2
    ops = ["0 g"]
    ops += [
        _rect(x0 + i * square, y0 + j * square, square, square) + " f"
        for j in range(ny)
        for i in range(nx)
        if (i + j) % 2 == 0
    ]
    print(f"full page: {nx} x {ny} squares of {square:g} mm")
    return "\n".join(ops)


def _circle(cx, cy, r) -> str:
    k = 0.5523 * r  # four Bezier quarter arcs
    pts = [
        f"{_n(cx + r)} {_n(cy)} m",
        f"{_n(cx + r)} {_n(cy + k)} {_n(cx + k)} {_n(cy + r)} {_n(cx)} {_n(cy + r)} c",
        f"{_n(cx - k)} {_n(cy + r)} {_n(cx - r)} {_n(cy + k)} {_n(cx - r)} {_n(cy)} c",
        f"{_n(cx - r)} {_n(cy - k)} {_n(cx - k)} {_n(cy - r)} {_n(cx)} {_n(cy - r)} c",
        f"{_n(cx + k)} {_n(cy - r)} {_n(cx + r)} {_n(cy - k)} {_n(cx + r)} {_n(cy)} c",
    ]
    return " ".join(pts) + " S"


def card_content(size_mm: tuple[float, float], paper: tuple[float, float]) -> str:
    """Two placement cards (one spare): the robot's footprint with its centre and headings.

    Cut on the outline and punch the centre. Put the hole over the target floor corner, turn the
    card until the edge ticks of the wanted heading sit on the grid lines (0 / 90 degrees) or on
    the diagonal through the corners (45 degrees), then set the robot on the outline.
    """
    length, width = size_mm
    pw, ph = paper
    gap = 20.0
    x_start = (pw - 2 * length - gap) / 2
    cy = ph / 2 + 10
    ops = ["0 g 0 G"]
    for k in range(2):
        x0 = x_start + k * (length + gap)
        cx = x0 + length / 2
        ops.append("0.4 w " + _rect(x0, cy - width / 2, length, width) + " S")
        ops.append("0.4 w " + _circle(cx, cy, 3.0))
        # solid ticks on the edge midpoints: they sit on the grid lines through the corner
        ops.append("0.8 w " + _line(x0, cy, x0 + 9, cy) + " " + _line(x0 + length - 9, cy, x0 + length, cy))
        ops.append(_line(cx, cy - width / 2, cx, cy - width / 2 + 9) + " "
                   + _line(cx, cy + width / 2 - 9, cx, cy + width / 2))
        # dashed rays at 45 degrees to the heading: they point along the diagonal of the squares
        reach = (width / 2) / np.sin(np.pi / 4)
        ops.append("0.4 w [2.5 2] 0 d")
        for sx in (1, -1):
            for sy in (1, -1):
                d = reach * np.sqrt(0.5)
                ops.append(_line(cx + sx * 6 * 0.7071, cy + sy * 6 * 0.7071, cx + sx * d, cy + sy * d))
        ops.append("[] 0 d")
        # heading arrow, robot front to the right
        tip = x0 + length - 14
        ops.append("0.8 w " + _line(cx + 6, cy, tip, cy))
        ops.append(_line(tip, cy, tip - 4, cy + 2.5) + " " + _line(tip, cy, tip - 4, cy - 2.5))
        ops.append(_text(x0, cy + width / 2 + 5, 8, "front ->" if k == 0 else "spare"))
    lines = [
        ("Hole over the target floor corner. 0 / 90 deg: the solid edge ticks sit on the grid lines "
         "through that corner."),
        "45 deg: the dashed lines point along the diagonal through the corners. Arrow = robot front.",
        "Set the robot on the outline, card stays under it for the shot.",
    ]
    ops.append(_text(x_start, ph - 25, 14, "PLACEMENT CARD"))
    ops.append(_text(x_start, ph - 33, 9, f"Cut on the outline ({length:g} x {width:g} mm), punch the centre circle."))
    for n, text in enumerate(lines):
        ops.append(_text(x_start, cy - width / 2 - 20 - 7 * n, 9, text))
    ops.append(_text(x_start, 18, 9, "Print at 100% / actual size. Check the outline against the robot."))
    return "\n".join(ops)


def build_pdf(streams: list[str], paper: tuple[float, float]) -> bytes:
    media = f"[0 0 {_n(paper[0])} {_n(paper[1])}]"
    kids = " ".join(f"{4 + 2 * i} 0 R" for i in range(len(streams)))
    objects = [
        "<< /Type /Catalog /Pages 2 0 R /ViewerPreferences << /PrintScaling /None >> >>",
        f"<< /Type /Pages /Kids [{kids}] /Count {len(streams)} >>",
        "<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>",
    ]
    for i, stream in enumerate(streams):
        objects.append(
            f"<< /Type /Page /Parent 2 0 R /MediaBox {media} "
            f"/Resources << /Font << /F1 3 0 R >> >> /Contents {5 + 2 * i} 0 R >>"
        )
        objects.append(f"<< /Length {len(stream)} >>\nstream\n{stream}\nendstream")

    out = bytearray(b"%PDF-1.4\n")
    offsets = []
    for number, body in enumerate(objects, start=1):
        offsets.append(len(out))
        out += f"{number} 0 obj\n{body}\nendobj\n".encode("ascii")
    xref = len(out)
    out += f"xref\n0 {len(objects) + 1}\n0000000000 65535 f \n".encode()
    out += "".join(f"{o:010d} 00000 n \n" for o in offsets).encode()
    out += f"trailer\n<< /Size {len(objects) + 1} /Root 1 0 R >>\n".encode()
    out += f"startxref\n{xref}\n%%EOF\n".encode()
    return bytes(out)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--config", help="config directory")
    parser.add_argument("--out", type=Path, help="output file")
    parser.add_argument("--paper", choices=PAPERS_MM, default="letter")
    parser.add_argument(
        "--full-page", action="store_true", help="two spare pages of squares filling the paper"
    )
    parser.add_argument(
        "--card", action="store_true", help="robot placement cards for `twin validate` instead"
    )
    args = parser.parse_args(argv)

    board = load_board(args.config)
    paper = PAPERS_MM[args.paper]
    if args.card:
        size = load_robot(args.config).size_mm
        if size is None:
            raise SystemExit("robot.toml has no [size] table")
        streams = [card_content(size[:2], paper)]
    elif args.full_page:
        streams = [full_page_content(board.floor.square_mm, paper)] * 2
    else:
        streams = [page_content(face, paper) for face in (board.floor, board.wall)]
    if args.card:
        default = "out/card.pdf"
    else:
        default = "out/fullpage.pdf" if args.full_page else "out/platform.pdf"
    out = args.out or Path(default)
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_bytes(build_pdf(streams, paper))
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
