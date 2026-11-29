from missionmanager.behavior_tree import (
    Action,
    ReactiveSelector,
    Sequence,
    Status,
)


class Fixed(Action):
    def __init__(self, status):
        self.status = status

    def update(self):
        return self.status


def test_sequence_short_circuits_on_failure():
    tree = Sequence([Fixed(Status.SUCCESS), Fixed(Status.FAILURE), Fixed(Status.SUCCESS)])
    assert tree.tick() == Status.FAILURE


def test_reactive_selector_prefers_first_running_child():
    tree = ReactiveSelector([
        Fixed(Status.RUNNING),
        Fixed(Status.SUCCESS),
    ])
    assert tree.tick() == Status.RUNNING
    assert tree.tick() == Status.RUNNING
