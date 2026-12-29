"""Split a height grid into Webots collision boxes without merging over gaps."""
from itertools import groupby

import numpy as np


def rectangles(levels):
    """Merge equal neighbours into boxes: (left, right, bottom, top, level)."""
    active = {}
    for row, values in enumerate([*levels, np.zeros(0, int)]):
        spans, edge = set(), 0
        for value, group in groupby(values):
            end = edge + sum(1 for _ in group)
            if value:
                spans.add((edge, end, int(value)))
            edge = end
        for span in sorted(active.keys() - spans):
            yield span[0], span[1], active.pop(span), row, span[2]
        for span in sorted(spans - active.keys()):
            active[span] = row
