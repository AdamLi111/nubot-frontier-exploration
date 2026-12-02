"""
Find frontiers in an occupancy grid.

A frontier is the boundary between known free space and unknown space. Driving to
a frontier lets the robot see into the unknown space beyond it.
"""

from collections import deque

from nav_msgs.msg import MapMetaData
import numpy as np


def find_frontier_cells(grid: np.ndarray) -> np.ndarray:
    """
    Find the frontier cells of an occupancy grid.

    A frontier cell is a free cell with an unknown cell directly above, below,
    left, or right of it.

    Args:
        grid: Occupancy values indexed by [row, col], using the
            nav_msgs/OccupancyGrid convention: -1 is unknown, 0 is free, and
            1 to 100 is occupied.

    Returns:
        A boolean array with the shape of grid that is True at frontier cells.

    """
    unknown = grid == -1
    # shift the unknown cells one cell in each direction to mark their neighbors
    next_to_unknown = np.zeros_like(unknown)
    next_to_unknown[1:, :] |= unknown[:-1, :]
    next_to_unknown[:-1, :] |= unknown[1:, :]
    next_to_unknown[:, 1:] |= unknown[:, :-1]
    next_to_unknown[:, :-1] |= unknown[:, 1:]
    return (grid == 0) & next_to_unknown


def group_frontier_cells(frontier_cells: np.ndarray) -> list[list[tuple[int, int]]]:
    """
    Group touching frontier cells into frontiers with a breadth-first search.

    Cells that touch, including diagonally, belong to the same frontier.

    Args:
        frontier_cells: Boolean array that is True at frontier cells.

    Returns:
        The frontiers, each a list of (row, col) cells.

    """
    unvisited = {(row, col) for row, col in np.argwhere(frontier_cells).tolist()}
    frontiers = []
    while unvisited:
        start = unvisited.pop()
        frontier = [start]
        queue = deque([start])
        while queue:
            row, col = queue.popleft()
            for d_row in (-1, 0, 1):
                for d_col in (-1, 0, 1):
                    neighbor = (row + d_row, col + d_col)
                    if neighbor in unvisited:
                        unvisited.remove(neighbor)
                        frontier.append(neighbor)
                        queue.append(neighbor)
        frontiers.append(frontier)
    return frontiers


def cell_to_world(row: int, col: int, info: MapMetaData) -> tuple[float, float]:
    """
    Convert a grid cell to the position of its center in the grid's frame.

    Args:
        row: Row of the cell.
        col: Column of the cell.
        info: Size, resolution, and origin of the grid.

    Returns:
        The (x, y) position of the center of the cell.

    """
    x = info.origin.position.x + (col + 0.5) * info.resolution
    y = info.origin.position.y + (row + 0.5) * info.resolution
    return x, y


def world_to_cell(x: float, y: float, info: MapMetaData) -> tuple[int, int] | None:
    """
    Convert a position in the grid's frame to the grid cell that contains it.

    Args:
        x: x coordinate of the position.
        y: y coordinate of the position.
        info: Size, resolution, and origin of the grid.

    Returns:
        The (row, col) of the cell, or None if the position is outside the grid.

    """
    col = int((x - info.origin.position.x) // info.resolution)
    row = int((y - info.origin.position.y) // info.resolution)
    if 0 <= row < info.height and 0 <= col < info.width:
        return row, col
    return None
