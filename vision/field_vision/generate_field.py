"""Generate a print-ready vector soccer field PDF with embedded ArUco corner markers.

Uses a deep tennis-court navy blue background (#123458) so a yellow tennis ball
(HSV H in [25, 38]) has zero background interference, while keeping crisp white
pitch lines and DICT_4X4_50 ArUco corner markers (IDs 0-3) aligned with config.py.

Usage:
  python -m field_vision.generate_field --out path/to/soccer_blue_aruco.pdf
"""
import argparse
import math
import os
import cv2
from reportlab.lib.colors import HexColor
from reportlab.pdfgen import canvas

try:
    from . import config as C
except ImportError:
    class C:
        ARUCO_DICT = "DICT_4X4_50"
        MAT_LENGTH = 2.362
        MAT_WIDTH = 1.143
        CORNER_MARKER_SIZE = 0.10
        CORNER_MARKERS = {
            0: (0.120, 0.110),
            1: (2.362 - 0.120, 0.110),
            2: (2.362 - 0.120, 1.143 - 0.110),
            3: (0.120, 1.143 - 0.110),
        }
        GOAL_HALF_WIDTH = 0.28


PT_PER_M = 72.0 / 0.0254
DEFAULT_OUT = "soccer_blue_aruco.pdf"

FIELD_BG_HEX = "#123458"
LINE_HEX = "#FFFFFF"
LABEL_HEX = "#6B8BA4"


def m2pt(meters: float) -> float:
    return meters * PT_PER_M


def draw_pitch(c: canvas.Canvas) -> None:
    """Draw the navy-blue mat and white vector soccer pitch markings."""
    L = C.MAT_LENGTH
    W = C.MAT_WIDTH
    cy = W / 2.0
    cx = L / 2.0

    # Full mat background
    c.setFillColor(HexColor(FIELD_BG_HEX))
    c.rect(0, 0, m2pt(L), m2pt(W), stroke=0, fill=1)

    # Playing field bounds (centered symmetrically on the mat)
    field_len = 1.960
    field_wid = 0.986
    x0 = (L - field_len) / 2.0  # 0.201 m
    x1 = x0 + field_len         # 2.161 m
    y0 = (W - field_wid) / 2.0  # 0.0785 m
    y1 = y0 + field_wid         # 1.0645 m

    c.setStrokeColor(HexColor(LINE_HEX))
    c.setFillColor(HexColor(LINE_HEX))
    c.setLineCap(1)
    c.setLineJoin(1)

    # Outer boundary & halfway line (8 mm)
    c.setLineWidth(m2pt(0.008))
    c.rect(m2pt(x0), m2pt(y0), m2pt(field_len), m2pt(field_wid), stroke=1, fill=0)
    c.line(m2pt(cx), m2pt(y0), m2pt(cx), m2pt(y1))

    # Center circle (5 mm) & center spot (8 mm radius)
    c.setLineWidth(m2pt(0.005))
    c.circle(m2pt(cx), m2pt(cy), m2pt(0.132), stroke=1, fill=0)
    c.circle(m2pt(cx), m2pt(cy), m2pt(0.008), stroke=0, fill=1)

    # Penalty boxes (depth 0.231 m, width 2 * GOAL_HALF_WIDTH = 0.560 m)
    pen_depth = 0.231
    pen_half_w = C.GOAL_HALF_WIDTH
    c.rect(
        m2pt(x0),
        m2pt(cy - pen_half_w),
        m2pt(pen_depth),
        m2pt(2.0 * pen_half_w),
        stroke=1,
        fill=0,
    )
    c.rect(
        m2pt(x1 - pen_depth),
        m2pt(cy - pen_half_w),
        m2pt(pen_depth),
        m2pt(2.0 * pen_half_w),
        stroke=1,
        fill=0,
    )

    # Penalty arcs (radius 0.130 m, centered 0.153 m inside each goal line)
    arc_r = 0.130
    arc_inset = 0.153
    half_ang_deg = math.degrees(math.acos((pen_depth - arc_inset) / arc_r))

    lcx = x0 + arc_inset
    c.arc(
        m2pt(lcx - arc_r),
        m2pt(cy - arc_r),
        m2pt(lcx + arc_r),
        m2pt(cy + arc_r),
        startAng=-half_ang_deg,
        extent=2.0 * half_ang_deg,
    )
    rcx = x1 - arc_inset
    c.arc(
        m2pt(rcx - arc_r),
        m2pt(cy - arc_r),
        m2pt(rcx + arc_r),
        m2pt(cy + arc_r),
        startAng=180.0 - half_ang_deg,
        extent=2.0 * half_ang_deg,
    )

    # Corner quarter-arcs (radius 0.035 m)
    cr = 0.035
    corners = [
        (x0, y0, 0.0),
        (x1, y0, 90.0),
        (x1, y1, 180.0),
        (x0, y1, 270.0),
    ]
    for kx, ky, start_ang in corners:
        c.arc(
            m2pt(kx - cr),
            m2pt(ky - cr),
            m2pt(kx + cr),
            m2pt(ky + cr),
            startAng=start_ang,
            extent=90.0,
        )


def draw_aruco_markers(c: canvas.Canvas) -> None:
    """Draw vector DICT_4X4_50 corner markers (IDs 0-3) with 1 cm white quiet zones."""
    aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, C.ARUCO_DICT))
    size_m = C.CORNER_MARKER_SIZE
    quiet_m = 0.010
    outer_m = size_m + 2.0 * quiet_m
    cells = 6  # DICT_4X4_50: 4x4 data + 1-cell border on each side
    cell_m = size_m / cells

    for mid, (mx, my) in C.CORNER_MARKERS.items():
        # White quiet-zone background
        c.setFillColor(HexColor("#FFFFFF"))
        c.rect(
            m2pt(mx - outer_m / 2.0),
            m2pt(my - outer_m / 2.0),
            m2pt(outer_m),
            m2pt(outer_m),
            stroke=0,
            fill=1,
        )

        # 6x6 ArUco bit matrix (row 0 is top/+y, col 0 is left/-x)
        grid = cv2.aruco.generateImageMarker(aruco_dict, mid, cells)
        left_m = mx - size_m / 2.0
        top_m = my + size_m / 2.0

        c.setFillColor(HexColor("#000000"))
        for row in range(cells):
            for col in range(cells):
                if grid[row, col] == 0:
                    rx = left_m + col * cell_m
                    ry = top_m - (row + 1) * cell_m
                    c.rect(m2pt(rx), m2pt(ry), m2pt(cell_m), m2pt(cell_m), stroke=0, fill=1)

        # Subtle operator label outside the quiet zone
        c.setFillColor(HexColor(LABEL_HEX))
        font_pt = m2pt(0.006)
        c.setFont("Helvetica", font_pt)
        if my < C.MAT_WIDTH / 2.0:
            label_y = my - outer_m / 2.0 - 0.012
        else:
            label_y = my + outer_m / 2.0 + 0.007
        c.drawCentredString(m2pt(mx), m2pt(label_y), f"ID {mid}")


def generate_pdf(out_path: str, preview_path: str | None = None, preview_dpi: int = 30) -> None:
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    page_w = m2pt(C.MAT_LENGTH)
    page_h = m2pt(C.MAT_WIDTH)

    c = canvas.Canvas(out_path, pagesize=(page_w, page_h))
    c.setTitle("Mini Soccer Field (Navy Blue + ArUco)")
    draw_pitch(c)
    draw_aruco_markers(c)
    c.showPage()
    c.save()
    print(f"Wrote {out_path} ({C.MAT_LENGTH:.3f}m x {C.MAT_WIDTH:.3f}m)")

    if preview_path:
        import pymupdf

        os.makedirs(os.path.dirname(os.path.abspath(preview_path)), exist_ok=True)
        doc = pymupdf.open(out_path)
        pix = doc[0].get_pixmap(dpi=preview_dpi, alpha=False)
        pix.save(preview_path)
        print(f"Wrote preview {preview_path} ({pix.width}x{pix.height})")


def main() -> None:
    ap = argparse.ArgumentParser(description="Generate navy-blue soccer field PDF with ArUco markers.")
    ap.add_argument("--out", default=DEFAULT_OUT, help="Output PDF path")
    ap.add_argument("--preview", default=None, help="Optional preview PNG path")
    ap.add_argument("--preview-dpi", type=int, default=30, help="Preview render DPI")
    args = ap.parse_args()
    generate_pdf(args.out, args.preview, args.preview_dpi)


if __name__ == "__main__":
    main()
