# #!/usr/bin/env python
"""
@file   intersections/controlled_intersection_container.py
@author  Tim Barker
@date    14/12/2026

"""

import numpy as np
from interface import getdata

class BasicIntersectionContainer():
    """Container class for controlled intersections. Methods for adding intersections and running a ubiquitous update method
    for each intersection at every time step. Actions are therefore defined within the intersection class itself."""

    def __init__(self):
        self._ids = []
        self._id2intersection = {}
        self._lane_subscriptions = getdata.LaneSubscription()

    def create_intersection(self, id, intersection_factory, *args, **kwargs):
        """Construct an intersection with ``intersection_factory(*args, **kwargs)``
        and register it under ``id``. Returns the new intersection."""
        intersection_object = intersection_factory(*args, **kwargs)
        self.add_intersection(id, intersection_object)
        return intersection_object

    def add_intersection(self, id, intersection_object):
        self._ids.append(id)
        self._id2intersection.update({id:intersection_object})

    def update_lane_subscription(self):
        self._lane_subscriptions.update_subscription_with_sumo()

    def controlled_intersections_step(self, step):
        self.update_lane_subscription()
        for controlled_intersection in self._id2intersection.values():
            controlled_intersection.step()

    def enable_lanes_subscription(self):

        all_lanes = {}  # dict as an ordered set

        for intersection in self._id2intersection.values():
            all_lanes.update(dict.fromkeys(intersection._incoming_lanes))
            all_lanes.update(dict.fromkeys(intersection._outgoing_lanes))

        self._lane_subscriptions.activate_subscription(list(all_lanes))


if __name__ =='__main__':

    bic = BasicIntersectionContainer()
