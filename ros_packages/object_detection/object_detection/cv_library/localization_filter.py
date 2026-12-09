from collections.abc import Callable
from itertools import combinations

import numpy as np

from .cv_dataclasses import Frustum, LocalizationFilterParameters, LocalizationResultsMap

# Location and positions should be in a east (x), north (y), up (maybe?) in meters. Origin would be the first position we get

# Step 1: Calculate new position
# Step 1: remove duplicates. Merge tracks. Recalculate position
# Step 2: Monitor full-faith
# Step 3: calculate if it is in frustum
# Step 4: Adjust trust value

class FilteredResult:
    def __init__(self) -> None:
        self.current_result = None # Averaged result
        self.is_valid = False
        self.oid = -1 # object id
        self.cid = -1 # class id
        self.class_name = None
        self.trust = 1
        self.last_frame = -1 # Last time this object was updated

class LocalizationFilter:
    def __init__(self, info_callback: Callable[[str], None], delete_track_callback: Callable[[int], None]) -> None:
        self.info_callback = info_callback
        self.delete_track_callback = delete_track_callback
        self.params = LocalizationFilterParameters()
        self.results: dict[int, FilteredResult] = {}

    def filter_results(self, frustum: Frustum, frame_num: int, new_detections: LocalizationResultsMap) -> LocalizationResultsMap:
        """Filter results."""
        for oid, (cid, class_name, pos) in new_detections.items():
            if oid in self.results:
                self.results[oid].current_result = (self.results[oid].current_result * self.params.mu_ewa +
                                                    (1 - self.params.mu_ewa) * pos)
                self.results[oid].last_frame = frame_num
            else:
                self.results[oid] = FilteredResult()
                self.results[oid].current_result = pos
                self.results[oid].oid = oid
                self.results[oid].cid = cid
                self.results[oid].class_name = class_name
                self.results[oid].last_frame = frame_num
        self._remove_duplicates()
        self._update_trust(frustum, frame_num)
        return self._get_results()

    def _remove_duplicates(self) -> None:
        """Search the current results list. If two objects are within so many meters, merge the old into the new."""
        tracks_to_delete = {}

        for obj1, obj2 in combinations(self.results.values(), 2):
            if (obj1.cid == obj2.cid and obj1.oid not in tracks_to_delete and obj2.oid not in tracks_to_delete
                and self._dist(obj1, obj2) <= self.params.duplicate_threshold):
                tracks_to_delete[self._merge_tracks(obj1, obj2)] = True
        for oid in tracks_to_delete:
            del self.results[oid]
            self.delete_track_callback(oid)

    def _merge_tracks(self, obj1: FilteredResult, obj2: FilteredResult) -> int:
        # Merge sort. Returns the id to delete
        if (obj1.last_frame < obj2.last_frame):
            obj2.current_result = (obj2.current_result + obj1.current_result) / 2 # Maybe make it weighted
            obj2.trust = max(obj1.trust, obj2.trust)
            return obj1.oid # delete obj1
        else:
            obj1.current_result = (obj2.current_result + obj1.current_result) / 2 # Maybe make it weighted
            obj1.trust = max(obj1.trust, obj2.trust)
            return obj2.oid # Delete obj2

    def _update_trust(self, frustum: dict, frame_num: int) -> None:
        """
        Update trust function.
        If we see the object, increase its trust.
        If we don't see the object, but should (because it's in the frustum), decrease its trust.
        If the trust value falls below the threshold, mark the object as invalid.
        
        Not currently implemented but should is deleting an object after its trust falls to a certain value, maybe 0.
        """
        for obj in self.results.values():
            if obj.last_frame == frame_num: # We see the object
                obj.trust = max(self.params.max_trust, obj.trust + self.params.trust_hit)
                if (obj.trust >= self.params.trust_threshold):
                    obj.is_valid = True
            elif self._object_in_frustum(frustum, obj): # We don't see it but it should be seen
                obj.trust = min(0, obj.trust - self.params.trust_miss)
                if (obj.trust < self.params.trust_threshold):
                    obj.is_valid = False

    def _object_in_frustum(self, frustum: dict, obj: FilteredResult) -> bool:
        # Compare the object to all six vectors
        # Check the dot product, if it is < 0, it is outside the frustum
        v1 = obj.current_result - frustum['trf']
        v2 = obj.current_result - frustum['bln']
        return (np.dot(frustum.far, v1) >= 0
            and np.dot(frustum.right, v1) >= 0
            and np.dot(frustum.top, v1) >= 0
            and np.dot(frustum.left, v2) >= 0
            and np.dot(frustum.bottom, v2) >= 0
            and np.dot(frustum.near, v2) >= 0)

    def _get_results(self) -> LocalizationResultsMap:
        valid_results: LocalizationResultsMap = {}
        for oid, obj in self.results.items():
            if (obj.is_valid):
                valid_results[oid] = (obj.cid, obj.class_name, obj.current_result)
        return valid_results

    def _dist(self, obj1: FilteredResult, obj2: FilteredResult) -> float:
        # Calculate the distance between two objects
        return np.linalg.norm(obj1.current_result - obj2.current_result)

    def update_parameters(self, new_params: dict[str, int | float]) -> None:
        """Update parameters."""
        self.params.trust_threshold = new_params.get("trust_threshold", self.params.trust_threshold)
        self.params.trust_hit = new_params.get("trust_hit", self.params.trust_hit)
        self.params.trust_miss = new_params.get("trust_miss", self.params.trust_miss)
        self.params.max_trust = new_params.get("max_trust", self.params.max_trust)
        self.params.duplicate_threshold = new_params.get("duplicate_threshold", self.params.duplicate_threshold)
        self.params.mu_ewa = new_params.get("mu_ewa", self.params.mu_ewa)
