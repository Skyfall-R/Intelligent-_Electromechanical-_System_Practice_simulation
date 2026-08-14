"""二维任务级路线算法测试平台的稳定公共接口。"""

from .core import (
    Event,
    EpisodeResult,
    PlatformConfig,
    Target,
    available_algorithms,
    generate_scenario,
    load_algorithm_plugins,
    register_algorithm,
    run_episode,
    run_scenario,
)

__all__ = [
    "Event",
    "EpisodeResult",
    "PlatformConfig",
    "Target",
    "available_algorithms",
    "generate_scenario",
    "load_algorithm_plugins",
    "register_algorithm",
    "run_episode",
    "run_scenario",
]
