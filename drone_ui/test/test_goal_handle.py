"""Check that the handle shows where the drone can fly."""
from drone_msgs.msg import SafetyLayers
from drone_planning.grid import Layers
from drone_planning.safety import BLOCKED, HIDDEN, UNKNOWN
from drone_ui.goal_handle import allowed_height, FREE, NO_ENTRY, state_of, UNSEEN


def test_state_depends_on_place_and_height():
    msg = SafetyLayers(lowest=1.0, spacing=0.2, layers=2, data=[0, BLOCKED, HIDDEN, UNKNOWN])
    msg.info.resolution, msg.info.width, msg.info.height = 1.0, 2, 1
    layers = Layers(msg)
    assert state_of(layers, (0.5, 0.5, 1.0)) is FREE
    assert state_of(layers, (1.5, 0.5, 1.0)) is NO_ENTRY
    assert state_of(layers, (0.5, 0.5, 1.2)) is UNSEEN
    assert state_of(layers, (1.5, 0.5, 1.2)) is NO_ENTRY
    assert state_of(layers, (5.0, 0.5, 1.0)) is NO_ENTRY
    assert state_of(None, (0.5, 0.5, 1.0)) is NO_ENTRY


def test_height_goes_to_the_nearest_floor():
    def allowed(height):
        return round(allowed_height(height, [0.0, 2.7], 0.8, 2.0), 2)
    assert [allowed(h) for h in (0.1, 1.3, 2.4, 3.0, 3.9, 9.0)] == [0.8, 1.3, 2.0, 3.5, 3.9, 4.7]
