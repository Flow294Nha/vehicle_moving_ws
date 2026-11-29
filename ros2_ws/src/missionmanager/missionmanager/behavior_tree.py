"""Minimal reactive behavior-tree runtime with no external dependency."""

from enum import Enum
from typing import Iterable, Optional


class Status(str, Enum):
    SUCCESS = "SUCCESS"
    FAILURE = "FAILURE"
    RUNNING = "RUNNING"


class Behavior:
    def tick(self) -> Status:
        raise NotImplementedError


class Action(Behavior):
    def update(self) -> Status:
        raise NotImplementedError

    def tick(self) -> Status:
        return self.update()


class Sequence(Behavior):
    def __init__(self, children: Iterable[Behavior]) -> None:
        self.children = list(children)

    def tick(self) -> Status:
        for child in self.children:
            status = child.tick()
            if status != Status.SUCCESS:
                return status
        return Status.SUCCESS


class ReactiveSelector(Behavior):
    """Priority selector that keeps the currently running child active."""

    def __init__(self, children: Iterable[Behavior]) -> None:
        self.children = list(children)
        self._running_index: Optional[int] = None

    def tick(self) -> Status:
        if self._running_index is not None:
            status = self.children[self._running_index].tick()
            if status == Status.RUNNING:
                return Status.RUNNING
            self._running_index = None
        for index, child in enumerate(self.children):
            status = child.tick()
            if status != Status.FAILURE:
                if status == Status.RUNNING:
                    self._running_index = index
                return status
        return Status.FAILURE
