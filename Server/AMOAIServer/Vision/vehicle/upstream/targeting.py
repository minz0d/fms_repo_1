"""One-to-one image tracks and nearest-candidate selection within a forward corridor."""

from dataclasses import dataclass

type Box = tuple[float, float, float, float]


def area(box: Box) -> float:
    return (box[2] - box[0]) * (box[3] - box[1])


def overlap(a: Box, b: Box) -> float:
    width = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    height = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    return width * height


def iou(a: Box, b: Box) -> float:
    intersection = overlap(a, b)
    return intersection / max(area(a) + area(b) - intersection, 1e-8)


@dataclass(frozen=True, slots=True)
class Selection:
    bottom_y_min: float = 0.42
    center_x: float = 0.50
    far_half_width: float = 0.16
    near_half_width: float = 0.32
    association_iou: float = 0.30
    association_margin: float = 0.08
    track_expiry_s: float = 0.60
    challenger_ratio: float = 1.12
    switch_after_s: float = 0.25
    tail_overlap_min: float = 0.70
    tail_ambiguity_margin: float = 0.15
    light_conflict_margin: float = 0.12

    def __post_init__(self) -> None:
        if not (
            0 < self.bottom_y_min < 1
            and 0 < self.center_x < 1
            and 0 < self.far_half_width <= self.near_half_width <= 0.5
            and 0 < self.association_iou < 1
            and 0 <= self.association_margin < 1
            and 0 < self.switch_after_s < self.track_expiry_s
            and 1 < self.challenger_ratio < 3
            and 0 < self.tail_overlap_min <= 1
            and 0 <= self.tail_ambiguity_margin < 1
            and 0 <= self.light_conflict_margin < 1
        ):
            raise ValueError('Invalid forward selection parameters')


@dataclass(frozen=True, slots=True)
class Vehicle:
    track_id: int
    box: Box
    confidence: float
    stamp: float

    @property
    def apparent_height(self) -> float:
        return self.box[3] - self.box[1]


class ForwardTracker:
    def __init__(self, config: Selection) -> None:
        self.config = config
        self.tracks: dict[int, Vehicle] = {}
        self.next_id = 1
        self.target_id: int | None = None
        self.challenger: tuple[int, float] | None = None

    def update(
        self, detections: list[tuple[Box, float]], t: float, width: int, height: int
    ) -> tuple[list[Vehicle], Vehicle | None]:
        """Track current image detections and select a target using capture time."""
        self.tracks = {
            k: v
            for k, v in self.tracks.items()
            if t - v.stamp <= self.config.track_expiry_s
        }
        old = list(self.tracks.values())
        scores = [[iou(box, v.box) for v in old] for box, _ in detections]
        current = []
        used = set()
        for index, (box, confidence) in enumerate(detections):
            match = self._unambiguous_match(index, scores)
            if match is not None and old[match].track_id not in used:
                track_id = old[match].track_id
            else:
                track_id = self.next_id
                self.next_id += 1
            used.add(track_id)
            vehicle = Vehicle(track_id, box, confidence, t)
            current.append(vehicle)
        self.tracks.update((v.track_id, v) for v in current)
        front = [v for v in current if self._is_forward(v.box, width, height)]
        return current, self._select(front, t)

    def _unambiguous_match(self, i: int, scores: list[list[float]]) -> int | None:
        if not scores[i]:
            return None
        j = max(range(len(scores[i])), key=scores[i].__getitem__)
        score = scores[i][j]
        alternatives = [v for k, v in enumerate(scores[i]) if k != j]
        alternatives.extend(row[j] for k, row in enumerate(scores) if k != i)
        if (
            score < self.config.association_iou
            or score - max(alternatives, default=0.0) < self.config.association_margin
        ):
            return None
        return j

    def _is_forward(self, box: Box, width: int, height: int) -> bool:
        cfg = self.config
        x = (box[0] + box[2]) / (2 * width)
        y = box[3] / height
        depth = max(0.0, min(1.0, (y - cfg.bottom_y_min) / (1.0 - cfg.bottom_y_min)))
        half = cfg.far_half_width + depth * (cfg.near_half_width - cfg.far_half_width)
        return y >= cfg.bottom_y_min and abs(x - cfg.center_x) <= half

    def _select(self, front: list[Vehicle], t: float) -> Vehicle | None:
        if not front:
            self.challenger = None
            if self.target_id not in self.tracks:
                self.target_id = None
            return None
        best = max(front, key=lambda v: (v.apparent_height, v.box[3]))
        current = next((v for v in front if v.track_id == self.target_id), None)
        if current is None:
            return self._switch(best)
        if (
            best.apparent_height
            <= current.apparent_height * self.config.challenger_ratio
        ):
            self.challenger = None
            return current
        if self.challenger is None or self.challenger[0] != best.track_id:
            self.challenger = (best.track_id, t)
        if t - self.challenger[1] >= self.config.switch_after_s:
            return self._switch(best)
        return current

    def _switch(self, target: Vehicle) -> Vehicle:
        self.target_id = target.track_id
        self.challenger = None
        return target


def tail_owner(box: Box, vehicles: list[Vehicle], cfg: Selection) -> int | None:
    """Assign a lamp only when a unique current body owns its image region."""
    x, y = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    size = area(box)
    candidates = sorted(
        (overlap(box, v.box) / size, v.track_id)
        for v in vehicles
        if size > 0 and v.box[0] <= x <= v.box[2] and v.box[1] <= y <= v.box[3]
    )
    if not candidates or candidates[-1][0] < cfg.tail_overlap_min:
        return None
    if (
        len(candidates) > 1
        and candidates[-1][0] - candidates[-2][0] < cfg.tail_ambiguity_margin
    ):
        return None
    return candidates[-1][1]
