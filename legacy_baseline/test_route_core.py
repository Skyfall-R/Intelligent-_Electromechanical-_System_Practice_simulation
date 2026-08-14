import unittest

from route_core import Config, STRATEGIES, Target, route_cost, simulate, two_opt_order


class RouteCoreTests(unittest.TestCase):
    def test_two_opt_does_not_worsen_route(self):
        cfg = Config(capacity=4)
        targets = [
            Target(0, (1.0, 0.5), "red"),
            Target(1, (-0.8, 0.6), "yellow"),
            Target(2, (0.9, -0.4), "red"),
            Target(3, (-0.9, -0.5), "yellow"),
        ]
        baseline = route_cost(targets, cfg.start, cfg.depot, cfg.capacity)
        improved = two_opt_order(targets, cfg.start, cfg.depot, cfg.capacity)
        self.assertLessEqual(route_cost(improved, cfg.start, cfg.depot, cfg.capacity), baseline)

    def test_all_strategies_collect_all_targets(self):
        cfg = Config(capacity=4)
        for strategy in STRATEGIES:
            with self.subTest(strategy=strategy):
                result = simulate(strategy, seed=7, target_count=8, cfg=cfg)
                self.assertEqual(result.collected, 8)


if __name__ == "__main__":
    unittest.main()
