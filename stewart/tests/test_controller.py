import numpy as np
from stewart.controller import Controller
from stewart.geometry import Geometry, STEPS_PER_MM
from stewart.link import Link
from stewart.pico_sim import PicoSim


class Clock:
    def __init__(self):
        self.t = 0.0

    def __call__(self):
        return self.t


def setup():
    clock = Clock()
    pico = PicoSim(clock=clock)
    link = Link(pico, threaded=False)
    link.connect()
    controller = Controller(link, Geometry(), clock=clock)
    controller.start(np.zeros(6))
    return controller, pico, clock


def pico_mm(pico):
    return np.array(pico.steps) / STEPS_PER_MM


def run(controller, pico, clock, target, seconds):
    for _ in range(round(seconds / controller.dt)):
        controller.drive_to(target)
        clock.t += controller.dt
    controller.update_estimate()
    pico.advance()


def test_the_legs_reach_the_target():
    controller, pico, clock = setup()
    target = np.array([1.0, 2.0, -1.0, 0.5, 0.0, 3.0])
    run(controller, pico, clock, target, 1.0)
    assert np.allclose(pico_mm(pico), target, atol=1 / STEPS_PER_MM)


def test_the_estimate_follows_the_motors():
    controller, pico, clock = setup()
    run(controller, pico, clock, [40.0, -40.0, 10.0, 0.0, 5.0, -5.0], 0.2)
    assert np.allclose(controller.estimate, pico_mm(pico))


def test_the_estimate_stops_when_the_firmware_does():
    controller, pico, clock = setup()
    controller.drive_to([50.0] * 6)
    clock.t += 1.0
    controller.update_estimate()
    pico.advance()
    assert np.allclose(controller.estimate, pico_mm(pico))