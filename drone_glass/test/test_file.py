"""Check that panes come back from their file as they were."""
from drone_glass.glass_marker import read_panes, write_panes


def test_panes_survive_a_restart(tmp_path):
    path = tmp_path / 'new_folder' / 'glass.yaml'
    assert read_panes(path) == []
    panes = [((0.5, -2.0), (1.7, -2.0)), ((-2.5, 3.25), (-2.5, 4.75))]
    write_panes(path, panes)
    assert read_panes(path) == panes
    write_panes(path, [])
    assert read_panes(path) == []
