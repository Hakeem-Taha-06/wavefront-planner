"""Tests. Owner: Person 4. Run with: python -m unittest tests -v"""
import unittest

from cell_queue import CellQueue
from maps import EXAMPLE_MAP, EXAMPLE_START
from planner import planner


class QueueTests(unittest.TestCase):
    def test_first_in_first_out(self):
        queue = CellQueue()
        queue.enqueue((0, 0))
        queue.enqueue((0, 1))
        self.assertEqual(queue.dequeue(), (0, 0))
        self.assertEqual(queue.dequeue(), (0, 1))
        self.assertTrue(queue.is_empty())

    def test_empty_dequeue_raises(self):
        with self.assertRaises(IndexError):
            CellQueue().dequeue()


class PlannerTests(unittest.TestCase):
    @unittest.skip("TODO: type in the expected output from the PDF")
    def test_pdf_example(self):
        value_map, trajectory = planner(EXAMPLE_MAP, *EXAMPLE_START)

    # TODO: start on goal, on obstacle, outside map; walled-off goal; no goal;
    # no border; single row; narrow corridor; diagonal gap; large open map.


if __name__ == "__main__":
    unittest.main()
