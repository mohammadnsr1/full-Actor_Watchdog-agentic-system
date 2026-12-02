"""depth_obstacles.OccupancyGrid: persistence before it counts, fading after, clusters."""
import numpy as np

from cell_planning_curobo.depth_obstacles import OccupancyGrid


def grid():
    return OccupancyGrid([0, 0, 0], [1, 1, 1], 0.1, hit=1.0, miss=0.5, occupied_at=2.5, max_score=5.0)


def test_needs_several_frames_then_fades():
    g = grid()
    blob = np.array([[0.55, 0.55, 0.55], [0.56, 0.54, 0.55]])
    g.update(blob)
    g.update(blob)
    assert not g.occupied().any()                 # 2 frames: 2.0 < 2.5
    g.update(blob)
    assert g.occupied().sum() == 1                # 3 frames: counts
    for _ in range(3):
        g.update(np.zeros((0, 3)))
    assert g.occupied().sum() == 0                # unseen: fades (3.0 - 1.5 < 2.5)


def test_clusters_and_out_of_bounds():
    g = grid()
    a = np.array([[0.15, 0.15, 0.15], [0.25, 0.15, 0.15]])          # two touching voxels
    b = np.array([[0.85, 0.85, 0.85]])                                # one apart
    far = np.array([[2.0, 2.0, 2.0]])                                 # outside: ignored
    for _ in range(4):
        g.update(np.vstack([a, b, far]))
    cl = g.clusters(10)
    assert [c[2] for c in cl] == [2, 1]
    lo, hi, _ = cl[0]
    assert np.allclose(lo, [0.1, 0.1, 0.1]) and np.allclose(hi, [0.3, 0.2, 0.2])
    g.clear()
    assert g.clusters(10) == []
