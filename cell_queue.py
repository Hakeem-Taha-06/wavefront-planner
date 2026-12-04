"""FIFO queue of cells. Owner: Person 1.

TEMPORARY: the deque version lets others work now. Replace the inside of this
class with your own implementation, keeping the method names and behaviour.
No deque may remain at submission.
"""
from collections import deque


class CellQueue:
    def __init__(self):
        self._items = deque()

    def enqueue(self, cell):
        """Add a (row, col) tuple at the back. O(1)."""
        self._items.append(cell)

    def dequeue(self):
        """Remove and return the oldest cell. Raise IndexError if empty. O(1)."""
        return self._items.popleft()

    def is_empty(self):
        """Return True if the queue holds no cells."""
        return not self._items
