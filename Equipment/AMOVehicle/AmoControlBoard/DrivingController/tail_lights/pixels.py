"""Map the two physical rear groups to acknowledged Pinky SetLed requests."""

from collections.abc import Callable
from dataclasses import dataclass

from interfaces.vehicle_lights import Light

BLACK = (0, 0, 0)
RED = (255, 0, 0)
YELLOW = (255, 255, 0)


@dataclass(frozen=True, slots=True)
class Mapping:
    left_pixels: tuple[int, ...]
    right_pixels: tuple[int, ...]

    def __post_init__(self):
        for name in ('left_pixels', 'right_pixels'):
            pixels = getattr(self, name)
            if (
                not isinstance(pixels, (tuple, list))
                or not pixels
                or any(type(p) is not int or not 0 <= p <= 2147483647 for p in pixels)
            ):
                raise ValueError('Specify nonempty groups of valid SetLed indices')
            object.__setattr__(self, name, tuple(pixels))
        all_pixels = self.left_pixels + self.right_pixels
        if len(set(all_pixels)) != len(all_pixels):
            raise ValueError('Rear pixel indices must be unique across both groups')

    def plan(self, light: Light) -> list[dict]:
        def request(pixels, color):
            r, g, b = color
            return dict(command='set_pixel', pixels=list(pixels), r=r, g=g, b=b)

        left, right = self.left_pixels, self.right_pixels
        if light == Light.OFF:
            return [request(left + right, BLACK)]
        if light == Light.RED:
            return [request(left + right, RED)]
        if light == Light.LEFT:
            return [request(right, BLACK), request(left, YELLOW)]
        if light == Light.RIGHT:
            return [request(left, BLACK), request(right, YELLOW)]
        raise ValueError('Cannot display an unknown observation')


class RearLights:
    """Cache only fully acknowledged states. A partial write invalidates the cache."""

    def __init__(self, mapping: Mapping, send: Callable[[dict], None]):
        self.mapping = mapping
        self.send = send
        self.applied = None

    def show(self, light: Light):
        if self.applied == light:
            return
        requests = self.mapping.plan(light)
        self.applied = None
        for request in requests:
            self.send(request)
        self.applied = light
