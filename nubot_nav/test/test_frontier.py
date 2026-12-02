"""Unit tests for frontier detection."""

from nav_msgs.msg import MapMetaData
from nubot_nav.frontier import (cell_to_world, find_frontier_cells,
                                group_frontier_cells, world_to_cell)
import numpy as np


def test_frontier_cells_are_free_cells_next_to_unknown() -> None:
    """Only free cells that share a side with an unknown cell are frontier cells."""
    grid = np.array([[0, 0, -1],
                     [0, 100, -1],
                     [0, 0, 0]])
    expected = np.array([[False, True, False],
                         [False, False, False],
                         [False, False, True]])
    assert np.array_equal(find_frontier_cells(grid), expected)


def test_known_grid_has_no_frontier() -> None:
    """A grid without unknown cells has no frontier cells."""
    grid = np.array([[0, 0], [100, 0]])
    assert not find_frontier_cells(grid).any()


def test_touching_cells_form_one_frontier() -> None:
    """Cells that touch, even diagonally, are grouped into the same frontier."""
    cells = np.array([[True, False, False, False],
                      [False, True, False, True],
                      [False, False, False, True]])
    frontiers = group_frontier_cells(cells)
    assert sorted(sorted(frontier) for frontier in frontiers) == [
        [(0, 0), (1, 1)],
        [(1, 3), (2, 3)],
    ]


def test_cell_and_world_conversions_are_inverses() -> None:
    """Converting a cell to a position and back gives the same cell."""
    info = MapMetaData(resolution=0.5, width=4, height=3)
    info.origin.position.x = -1.0
    info.origin.position.y = 2.0
    assert cell_to_world(2, 1, info) == (-0.25, 3.25)
    assert world_to_cell(-0.25, 3.25, info) == (2, 1)


def test_position_outside_grid_has_no_cell() -> None:
    """Positions outside the grid do not map to a cell."""
    info = MapMetaData(resolution=0.5, width=4, height=3)
    assert world_to_cell(-0.1, 0.0, info) is None
    assert world_to_cell(0.0, 1.5, info) is None
