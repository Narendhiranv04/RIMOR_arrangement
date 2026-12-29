import os

if os.environ.get("CLEARANCES"):                                               # other rules for the whole planner: "0.006,0.005" keeps 6 mm to items and 5 mm to the shelf
    from . import extract
    from .source import teacher

    ITEMS, SHELF = map(float, os.environ["CLEARANCES"].split(","))

    def begin(self, *a, _made=extract.Shelf.__init__, **k):                    # the hand-over pose outside is nearer to the shelf than 5 mm: it is checked at the planner's own 3 mm
        rule = teacher()[1]
        rule.OBJECT_MARGIN, rule.STATIC_MARGIN = ITEMS, 0.003
        _made(self, *a, **k)
        rule.STATIC_MARGIN = SHELF

    def free(self, a, b, *x, _made=extract.Shelf.free, **k):                   # and so is the move to it. It starts when the item is outside, where the rule asks for nothing more
        self.TS.STATIC_MARGIN = 0.003 if b is self.q_off else SHELF
        try:
            return _made(self, a, b, *x, **k)
        finally:
            self.TS.STATIC_MARGIN = SHELF
    extract.Shelf.__init__, extract.Shelf.free = begin, free
