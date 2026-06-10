# core/diemap.py
"""
Die Map Calculator
==================
Computes the grid of die-center coordinates in P200L mils from
the four measured wafer corner positions.

The wafer is treated as a parallelogram defined by its four corners.
A bilinear interpolation grid is built so that the die map correctly
follows any slight tilt or skew of the wafer on the chuck.

Coordinate system: P200L mils (1 mil = 0.001 inch = 25.4 µm)
Die index size   : 0.5 inch = 500 mils (user-specified)
"""

import numpy  as np
import pandas as pd
import matplotlib.pyplot  as plt
import matplotlib.patches as mpatches
from typing import List, Tuple, Optional


class DieMap:
    """
    Represents the complete die layout on a wafer.

    Parameters
    ----------
    corners : dict with keys bottom_left, bottom_right, top_right, top_left
              each value is (x_mils, y_mils)
    die_pitch_mils : center-to-center distance between adjacent dies (mils)
    wafer_diameter_mils : used for circular edge exclusion
    edge_exclusion_mils : margin inside wafer edge to skip
    """

    def __init__(
        self,
        corners: dict,
        die_pitch_mils:       float = 500.0,
        wafer_diameter_mils:  float = 4000.0,
        edge_exclusion_mils:  float = 200.0,
    ):
        self.corners             = corners
        self.die_pitch           = die_pitch_mils
        self.wafer_diam          = wafer_diameter_mils
        self.edge_exclusion      = edge_exclusion_mils

        # Corner coordinates as numpy arrays
        self.bl = np.array(corners["bottom_left"])
        self.br = np.array(corners["bottom_right"])
        self.tr = np.array(corners["top_right"])
        self.tl = np.array(corners["top_left"])

        # Derived geometry
        self._compute_geometry()
        self._build_grid()

    # ── Geometry ─────────────────────────────────────────────────────────

    def _compute_geometry(self) -> None:
        """
        Compute wafer centre, alignment angle, and row/column counts.
        The bottom edge vector gives the X-axis direction of the die grid.
        The left edge vector gives the Y-axis direction.
        """
        # Wafer centre (centroid of four corners)
        self.center = (self.bl + self.br + self.tr + self.tl) / 4.0

        # Bottom edge → X direction of die grid
        bottom_vec  = self.br - self.bl
        bottom_len  = np.linalg.norm(bottom_vec)
        self.x_hat  = bottom_vec / bottom_len          # unit X of die grid

        # Left edge → Y direction of die grid
        left_vec    = self.tl - self.bl
        left_len    = np.linalg.norm(left_vec)
        self.y_hat  = left_vec / left_len              # unit Y of die grid

        # Alignment angle (radians) between stage X-axis and die grid X-axis
        # Used by :PRB:AL command
        self.alignment_angle = float(np.arctan2(self.x_hat[1], self.x_hat[0]))

        # Number of die steps along each axis
        self.n_cols = max(1, int(np.round(bottom_len / self.die_pitch)))
        self.n_rows = max(1, int(np.round(left_len   / self.die_pitch)))

        # Actual pitch (recomputed to span corners evenly)
        self.pitch_x = bottom_len / max(self.n_cols, 1)
        self.pitch_y = left_len   / max(self.n_rows, 1)

    def _build_grid(self) -> None:
        """
        Build the full grid of die-center positions using bilinear
        interpolation over the parallelogram.

        die_centers: list of dicts with keys
            col, row, x_mils, y_mils, in_die_zone
        """
        records = []
        half_x  = self.pitch_x / 2.0
        half_y  = self.pitch_y / 2.0

        for row in range(self.n_rows):
            for col in range(self.n_cols):
                # Normalised position in [0, 1] × [0, 1]
                u = (col + 0.5) / self.n_cols    # along X (bottom→right)
                v = (row + 0.5) / self.n_rows    # along Y (bottom→top)

                # Bilinear interpolation of parallelogram corners
                # P = (1-u)(1-v)·BL + u(1-v)·BR + (1-u)v·TL + uv·TR
                pos = (
                    (1 - u) * (1 - v) * self.bl +
                    u       * (1 - v) * self.br +
                    (1 - u) * v       * self.tl +
                    u       * v       * self.tr
                )

                x_mils = float(pos[0])
                y_mils = float(pos[1])

                # Circular edge exclusion: skip if too close to wafer edge
                dist_from_center = np.linalg.norm(pos - self.center)
                radius           = self.wafer_diam / 2.0
                in_zone          = dist_from_center <= (radius - self.edge_exclusion)

                records.append({
                    "col":     col,
                    "row":     row,
                    "x_mils":  x_mils,
                    "y_mils":  y_mils,
                    "in_zone": in_zone,
                    "tested":  False,
                    "passed":  None,
                })

        self.die_df = pd.DataFrame(records)

    # ── Public accessors ─────────────────────────────────────────────────

    @property
    def testable_dies(self) -> pd.DataFrame:
        """Return only dies within the active die zone."""
        return self.die_df[self.die_df["in_zone"]].reset_index(drop=True)

    def total_dies(self) -> int:
        return len(self.die_df)

    def testable_count(self) -> int:
        return int(self.die_df["in_zone"].sum())

    def get_die(self, col: int, row: int) -> Optional[pd.Series]:
        mask = (self.die_df["col"] == col) & (self.die_df["row"] == row)
        hits = self.die_df[mask]
        return hits.iloc[0] if len(hits) > 0 else None

    def mark_tested(self, col: int, row: int, passed: bool) -> None:
        mask = (self.die_df["col"] == col) & (self.die_df["row"] == row)
        self.die_df.loc[mask, "tested"] = True
        self.die_df.loc[mask, "passed"] = passed

    def snake_order(self) -> List[Tuple[int, int]]:
        """
        Return testable dies in snake (boustrophedon) order for minimum
        travel distance: left→right on even rows, right→left on odd rows.
        """
        testable = self.testable_dies.copy()
        result   = []
        for row in sorted(testable["row"].unique()):
            row_dies = testable[testable["row"] == row].sort_values("col")
            if row % 2 == 1:
                row_dies = row_dies.iloc[::-1]
            for _, d in row_dies.iterrows():
                result.append((int(d["col"]), int(d["row"])))
        return result

    def save(self, path: str) -> None:
        """Save die map to CSV."""
        self.die_df.to_csv(path, index=False)
        print(f"Die map saved to {path}")

    # ── Visualisation ────────────────────────────────────────────────────

    def plot(self, ax: Optional[plt.Axes] = None,
             show: bool = True) -> plt.Figure:
        """
        Draw the die map with:
          □ gray  = outside active zone (edge exclusion)
          □ blue  = testable, not yet tested
          □ green = tested and passed
          □ red   = tested and failed
          ○ black = wafer circle
        """
        if ax is None:
            fig, ax = plt.subplots(figsize=(8, 8))
        else:
            fig = ax.get_figure()

        # Wafer circle
        circle = plt.Circle(
            self.center, self.wafer_diam / 2.0,
            fill=False, edgecolor="black", linewidth=1.5, linestyle="--",
        )
        ax.add_patch(circle)

        # Die rectangles
        hw = self.pitch_x * 0.45   # half-width for display
        hh = self.pitch_y * 0.45

        for _, d in self.die_df.iterrows():
            if not d["in_zone"]:
                color = "#cccccc"
            elif d["tested"] and d["passed"] is True:
                color = "#4caf50"
            elif d["tested"] and d["passed"] is False:
                color = "#f44336"
            else:
                color = "#2196f3"

            rect = mpatches.FancyBboxPatch(
                (d["x_mils"] - hw, d["y_mils"] - hh),
                2 * hw, 2 * hh,
                boxstyle="round,pad=0.05",
                linewidth=0.5, edgecolor="black",
                facecolor=color, alpha=0.8,
            )
            ax.add_patch(rect)
            ax.text(d["x_mils"], d["y_mils"],
                    f"{int(d['col'])},{int(d['row'])}",
                    ha="center", va="center", fontsize=5)

        # Corner markers
        for name, pt in self.corners.items():
            ax.plot(*pt, "k+", markersize=8)
            ax.text(pt[0], pt[1], name[:2], fontsize=7, color="black")

        ax.set_aspect("equal")
        ax.set_xlabel("X (mils)")
        ax.set_ylabel("Y (mils)")
        ax.set_title(
            f"Wafer Die Map\n"
            f"{self.n_cols} cols × {self.n_rows} rows | "
            f"{self.testable_count()} testable dies"
        )
        ax.autoscale_view()

        # Legend
        legend_elements = [
            mpatches.Patch(facecolor="#2196f3", label="Testable"),
            mpatches.Patch(facecolor="#4caf50", label="Pass"),
            mpatches.Patch(facecolor="#f44336", label="Fail"),
            mpatches.Patch(facecolor="#cccccc", label="Excluded"),
        ]
        ax.legend(handles=legend_elements, loc="upper right", fontsize=8)

        if show:
            plt.tight_layout()
            plt.show()

        return fig
