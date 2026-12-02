"""SemanticGrid: the dense map in the /map cells, queried on the CPU."""
import numpy as np

from perception_core.semantic_grid import SemanticGrid

RED, GREEN, GREY = [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.4, 0.4, 0.4]
QUERY_RED = np.array([RED, GREY])   # [text] + one generic label, as DenseMap.text_features


def grid():
    """/map like: 5 cm cells, 40 x 20 cells from (-1, -0.5); z bins of 0.2 m from -0.5 m."""
    return SemanticGrid((-1.0, -0.5), 0.05, 40, 20, z_min=-0.5, z_bin=0.2, z_bins=10)


def test_a_voxel_fills_the_map_cells_it_covers_in_its_height_bin():
    g = grid()
    g.fill([[0.0, 0.0, 0.0]], [RED], [1.0], vox_size=0.1)
    i, j, k = g.cells()
    assert sorted(i) == [19, 19, 20, 20] and sorted(j) == [9, 9, 10, 10]   # the 2 x 2 /map cells around (0, 0)
    assert set(k) == {2}                                                    # 0.0 m is in [-0.1, 0.1)


def test_voxels_in_the_same_cell_and_bin_average_by_weight():
    g = grid()
    g.fill([[0.01, 0.01, 0.0], [0.02, 0.02, 0.05]], [RED, GREEN], [3.0, 1.0], vox_size=0.05)
    assert len(g.keys) == 1 and np.allclose(g.feat[0], [0.75, 0.25, 0], atol=1e-3) and g.weight[0] == 4.0


def test_the_answer_overlays_map_and_unseen_cells_stay_unknown():
    g = grid()
    g.fill([[0.0, 0.0, 0.0]], [RED], [1.0], vox_size=0.05)
    data = g.occupancy_data(g.relevancy_map(g.relevancy(QUERY_RED)))
    assert data.shape == (40 * 20,) and data[10 * 40 + 20] == 100 and (np.delete(data, 10 * 40 + 20) == -1).all()


def test_the_goal_is_the_dense_relevant_region_not_a_stray_cell():
    g = grid()
    blob = [[x, y, 0.0] for x in (0.3, 0.35, 0.4) for y in (0.0, 0.05, 0.1)]   # 9 red cells around (0.35, 0.05)
    g.fill(blob + [[-0.8, -0.3, 0.0]], [RED] * 10, [1.0] * 10, vox_size=0.05)     # + one far away
    (x, y), best = g.goal(g.relevancy_map(g.relevancy(QUERY_RED)))
    assert abs(x - 0.35) < 0.03 and abs(y - 0.05) < 0.03 and best > 0.9
    g.fill(blob, [GREEN] * 9, [1.0] * 9, vox_size=0.05)
    assert g.goal(g.relevancy_map(g.relevancy(QUERY_RED))) is None                # nothing red


def test_a_saved_grid_answers_the_same(tmp_path):
    g = grid()
    g.fill([[0.0, 0.0, 0.0], [0.5, 0.2, 1.0]], [RED, GREEN], [1.0, 2.0], vox_size=0.1)
    g.save(tmp_path / "grid.npz")
    h = SemanticGrid.load(tmp_path / "grid.npz")
    assert np.array_equal(h.relevancy_map(h.relevancy(QUERY_RED)), g.relevancy_map(g.relevancy(QUERY_RED)))
