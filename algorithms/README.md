# 算法插件目录

每个 `.py` 文件就是一个可独立替换的路线算法。平台启动时会自动加载本目录。

最小模板：

```python
from platform2d import register_algorithm

@register_algorithm("我的算法英文名")
def my_algorithm(session):
    for sweep_index in range(session.config.max_sweeps):
        session.result.sweeps += 1
        for waypoint in session.coverage_waypoints(sweep_index):
            session.move_to(waypoint)
            # session.known_targets() 只含相机已经发现的目标
            # session.collect(target.ident) 收集一个目标
        session.collect_known(optimize=True)
        if session.collected_count == session.expected_target_count:
            return
```

普通算法只能依据 `known_targets()` 决策。不要读取 `session.targets` 或
`session.remaining`，那是仿真真值；读取它们等同于作弊，只允许给 `oracle` 下界使用。
