"""The stand-alone demo parks the hero it spawns (scensim issue 204): until a command asks the
car to move, acb_bridge leaves a car at rest as its spawner left it, so the spawner holds it."""
import sys
import types


class _Control:
    def __init__(self, throttle=0.0, steer=0.0, brake=0.0, hand_brake=False, reverse=False,
                 manual_gear_shift=False, gear=0):
        self.throttle, self.steer, self.brake = throttle, steer, brake
        self.hand_brake, self.reverse = hand_brake, reverse
        self.manual_gear_shift, self.gear = manual_gear_shift, gear


class _Vehicle:
    id, type_id = 7, "vehicle.tesla.model3"

    def __init__(self):
        self.controls = []

    def apply_control(self, c):
        self.controls.append(c)


class _World:
    def __init__(self):
        self.vehicle = _Vehicle()

    def get_actors(self):
        return types.SimpleNamespace(filter=lambda _: [])

    def get_blueprint_library(self):
        bp = types.SimpleNamespace(set_attribute=lambda *a: None)
        return types.SimpleNamespace(find=lambda _: bp)

    def get_map(self):
        return types.SimpleNamespace(get_spawn_points=lambda: [types.SimpleNamespace(location="(0, 0, 0)")])

    def spawn_actor(self, bp, at):
        return self.vehicle


sys.modules.setdefault("carla", types.SimpleNamespace(VehicleControl=_Control))

from acb_scenario import demo_scenario  # noqa: E402


def test_the_hero_is_parked_at_its_spawn():
    d = demo_scenario.DemoScenario.__new__(demo_scenario.DemoScenario)
    d.world = _World()
    d.vehicle = None
    d.vehicle_blueprint = "vehicle.tesla.model3"
    d.spawn_index = 0
    d.destroy_existing_hero = lambda: None
    assert d.spawn_vehicle()
    (c,) = d.world.vehicle.controls
    assert (c.brake, c.hand_brake, c.throttle) == (1.0, True, 0.0)
