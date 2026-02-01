class Node:
    def __init__(self, pos, cost=0.0, is_start=False, is_goal=False):
        self.pos = pos
        self.cost = cost
        self.is_start = is_start
        self.is_goal = is_goal
        self.is_traversed = False
        self.parent = None
        self.children = set()

    def reset_node(self):
        self.cost = 0
        self.is_start = False
        self.is_goal = False
        self.is_traversed = False
        self.parent = None
        self.children = set()

    def set_parent(self, parent):
        if self.parent:
            self.parent.children.discard(self)
        self.parent = parent
        parent.children.add(self)

    def __eq__(self, other):
        return isinstance(other, Node) and self.pos == other.pos

    def __hash__(self):
        return hash(self.pos)
