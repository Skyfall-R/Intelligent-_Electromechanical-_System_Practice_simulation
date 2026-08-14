import unittest

from platform2d import (PlatformConfig, Target, available_algorithms,
                        register_algorithm, run_episode, run_scenario)


class Platform2DContractTests(unittest.TestCase):
    def test_default_algorithm_collects_every_target_without_breaking_constraints(self):
        result = run_episode(
            algorithm="sweep_then_2opt",
            seed=7,
            target_count=10,
            config=PlatformConfig(row_pitch_m=0.8, capacity=4),
        )

        self.assertTrue(result.success)
        self.assertEqual(result.collected, 10)
        self.assertLessEqual(result.max_load, 4)
        self.assertEqual(result.constraint_violations, [])
        self.assertTrue(any(event.kind == "pickup" for event in result.events))
        self.assertTrue(any(event.kind == "unload" for event in result.events))

    def test_new_algorithm_can_be_registered_without_editing_the_simulator(self):
        @register_algorithm("test_plugin")
        def test_plugin(session):
            session.run_coverage("sweep_then_2opt")

        self.assertIn("test_plugin", available_algorithms())
        result = run_episode("test_plugin", seed=3, target_count=6)
        self.assertTrue(result.success)

    def test_same_seed_is_exactly_reproducible(self):
        first = run_episode("online_nearest", seed=19, target_count=8)
        second = run_episode("online_nearest", seed=19, target_count=8)
        self.assertEqual(first, second)

    def test_sensor_failure_is_reported_as_failure_not_fake_success(self):
        result = run_episode(
            "sweep_then_2opt", seed=1, target_count=6,
            config=PlatformConfig(detection_probability=0.0),
        )
        self.assertFalse(result.success)
        self.assertEqual(result.collected, 0)
        self.assertIn("targets_remained_after_max_sweeps", result.constraint_violations)

    def test_invalid_experiment_parameters_are_rejected_early(self):
        with self.assertRaises(ValueError):
            PlatformConfig(capacity=0)
        with self.assertRaises(ValueError):
            PlatformConfig(detection_probability=1.1)

    def test_vehicle_routes_around_uncollected_target_instead_of_driving_over_it(self):
        # 目标0在去目标1的直线路径上；车不能用后部/侧面压过去。
        targets = [
            Target(0, -0.15, -0.48, "red"),
            Target(1, 0.80, -0.48, "yellow"),
        ]
        result = run_scenario("oracle_2opt", targets, PlatformConfig(), seed=0)
        self.assertTrue(result.success)
        self.assertFalse(any("non_intake_contact" in value
                             for value in result.constraint_violations))
        pickup_ids = [event.target_id for event in result.events if event.kind == "pickup"]
        self.assertCountEqual(pickup_ids, [0, 1])

    def test_replay_never_translates_and_rotates_in_the_same_event_interval(self):
        result = run_episode("sweep_then_2opt", seed=0, target_count=10)
        for previous, current in zip(result.events, result.events[1:]):
            moved = previous.position != current.position
            turned = abs(previous.heading_deg - current.heading_deg) > 1e-9
            self.assertFalse(moved and turned, (previous, current))


if __name__ == "__main__":
    unittest.main()
