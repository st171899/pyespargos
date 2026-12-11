"""Adapt the custom demos' saved antenna grids to the SDK layout."""

from copy import deepcopy

import numpy as np

from espargos.constants import ANTENNAS_PER_ROW, ROWS_PER_BOARD


def radar_layout(config, hosts=None):
    """Keep a named clock master without an aperture as reference-only."""
    if not config or "array" in config or "groups" in config:
        return config, hosts
    layout = {key: config[key] for key in ("boards", "clock_groups", "apertures", "installation_residual") if key in config}
    boards = layout["boards"]
    apertures = layout.get("apertures")
    if not apertures:
        return layout, hosts
    placed = {board for aperture in apertures.values() for board in aperture["boards"]}
    reference_only = boards.keys() - placed
    if not reference_only:
        return layout, hosts

    if hosts is not None and len(hosts) != len(boards):
        raise ValueError("Provide one distinct address per board in inventory order")
    layout = deepcopy(layout)
    addresses = dict(zip(boards, hosts)) if hosts is not None else {name: board["host"] for name, board in boards.items()}
    for group in layout.get("clock_groups", []):
        master = group.get("master")
        if master not in reference_only or master not in group["boards"] or "reference_controller" in group:
            continue
        del group["master"]
        group["reference_controller"] = addresses[master]
        group["boards"].remove(master)
        group.get("reference_cables", {}).pop(master, None)
        layout["boards"].pop(master)
        layout.get("installation_residual", {}).pop(master, None)
    return layout, [addresses[name] for name in layout["boards"]] if hosts is not None else None


def _placements(grid):
    by_board = {}
    for cell in np.ndindex(np.shape(grid)):
        board, row, col = grid[cell[0]][cell[1]].rsplit(".", 2)
        local = int(row), int(col)
        positions = by_board.setdefault(board, {})
        if local in positions:
            raise ValueError(f"{board}: duplicate antenna {row}.{col}")
        positions[local] = cell
    result = {}
    local = np.arange(ROWS_PER_BOARD * ANTENNAS_PER_ROW).reshape(ROWS_PER_BOARD, ANTENNAS_PER_ROW)
    for board, positions in by_board.items():
        corner = np.min(list(positions.values()), axis=0)
        for angle in (0, 90, 180, 270):
            tile = np.rot90(local, -(angle // 90))
            expected = {divmod(int(tile[cell]), ANTENNAS_PER_ROW): tuple(corner + cell) for cell in np.ndindex(tile.shape)}
            if positions == expected:
                result[board] = {"top_left": list(map(int, corner)), "rotation_deg": angle}
                break
        else:
            raise ValueError(f"{board}: antennas must occupy a complete rotated board")
    return result


def legacy_layout(config, reference_controller=None):
    """Keep installed combined-array files usable with native clock groups."""
    boards = config["boards"]
    master = config.get("reference-master")
    reference = reference_controller or config.get("reference_controller")
    if master is not None and boards[master].get("reference-only"):
        reference = reference or boards[master]["host"]
        master = None
    measurement = {name: {"host": entry["host"]} for name, entry in boards.items() if not entry.get("reference-only")}
    cables = {}
    for name in measurement:
        if cable := boards[name].get("cable"):
            cables[name] = {"length_m": cable.get("length", 0), "velocity_factor": cable.get("velocity_factor", 1)}
    clock = {"boards": list(measurement), "reference_cables": cables}
    if reference is not None:
        clock["reference_controller"] = reference
    elif master is not None:
        clock["master"] = master
    groups = config.get("groups")
    if groups:
        primary = config.get("primary-group", next(iter(groups)))
        panels = {name: _placements(groups[name]["array"]) for name in (primary, *(name for name in groups if name != primary))}
        if any(set(panel) != set(groups[name]["boards"]) for name, panel in panels.items()) or set().union(*panels.values()) != measurement.keys():
            raise ValueError("Aperture groups must place exactly the configured measurement boards")
    else:
        panels = {"array": _placements(config["array"])}
        if panels["array"].keys() != measurement.keys():
            raise ValueError("The array must place every measurement board")
    return {"boards": measurement, "clock_groups": [clock], "apertures": {name: {"boards": panel} for name, panel in panels.items()}}
