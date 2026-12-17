"""Auto-adapting 3S / 4S / 6S LiPo battery monitor using per-cell voltage thresholds."""

from dataclasses import dataclass
from typing import Optional, Union


def infer_cell_count(voltage_v: float) -> Optional[int]:
    """Infer LiPo cell count (3S, 4S, or 6S) from pack voltage."""
    if voltage_v <= 5.0:
        return None
    if voltage_v >= 19.2:
        return 6
    if voltage_v >= 13.0:
        return 4
    return 3


@dataclass
class BatteryStatus:
    """Evaluated pack and per-cell battery status."""
    voltage_v: Optional[float]
    cells: Optional[int]
    per_cell_v: Optional[float]
    remaining_pct: Optional[int]
    state: str  # "UNKNOWN" | "OK" | "WARN" | "RTL" | "CRITICAL"


class BatteryMonitor:
    """
    Evaluates pack health uniformly across 4S and 6S LiPo batteries
    without needing manual config edits when upgrading packs.
    """

    def __init__(
        self,
        configured_cells: Union[str, int] = "auto",
        warn_per_cell_v: float = 3.55,
        rtl_per_cell_v: float = 3.45,
        critical_per_cell_v: float = 3.30,
    ):
        self.configured_cells = configured_cells
        self.warn_per_cell_v = warn_per_cell_v
        self.rtl_per_cell_v = rtl_per_cell_v
        self.critical_per_cell_v = critical_per_cell_v
        self._latched_cells: Optional[int] = (
            int(configured_cells) if isinstance(configured_cells, int) else None
        )
        if isinstance(configured_cells, str) and configured_cells.isdigit():
            self._latched_cells = int(configured_cells)

    def evaluate(
        self,
        voltage_v: Optional[float],
        remaining_pct: Optional[int] = None,
    ) -> BatteryStatus:
        """Compute per-cell voltage and state from pack voltage."""
        if voltage_v is None or voltage_v <= 0.5:
            return BatteryStatus(
                voltage_v=voltage_v,
                cells=self._latched_cells,
                per_cell_v=None,
                remaining_pct=remaining_pct,
                state="UNKNOWN",
            )

        if self._latched_cells is None:
            self._latched_cells = infer_cell_count(voltage_v)

        cells = self._latched_cells or 4
        per_cell = round(voltage_v / float(cells), 3)

        if per_cell <= self.critical_per_cell_v:
            state = "CRITICAL"
        elif per_cell <= self.rtl_per_cell_v:
            state = "RTL"
        elif per_cell <= self.warn_per_cell_v:
            state = "WARN"
        else:
            state = "OK"

        return BatteryStatus(
            voltage_v=round(voltage_v, 2),
            cells=cells,
            per_cell_v=per_cell,
            remaining_pct=remaining_pct,
            state=state,
        )
