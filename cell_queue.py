"""FIFO queue of cells. Owner: Person 1.

TEMPORARY: the deque version lets others work now. Replace the inside of this
class with your own implementation, keeping the method names and behaviour.
No deque may remain at submission.
"""

class _Node:
    def __init__(self, val):
        self.val = val
        self.next = None
class CellQueue:

    def __init__(self):
        self.head = None
        self.tail = None
    
    def is_empty(self):
        return not self.head #if there's no head that means it is empty
    
    def enqueue(self,cell):
        node = _Node(cell)

        #if empty
        if(not self.tail):
            #make the new node the head and tail
            self.tail = node
            self.head = node
        else:
            self.tail.next = node
            self.tail = node
        

    def dequeue(self):
        if(not self.tail):
            raise IndexError("Empty")
        #store the value of the head
        val = self.head.val
        #removes the old head, by shifting the place of the head
        self.head = self.head.next
        #if the new head is None, then the cell is empty
        if not self.head:
            self.tail = None
        
        return val