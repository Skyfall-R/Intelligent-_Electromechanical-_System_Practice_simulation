"""示例插件：行末优先收红色高分物块，再按距离选择。"""

from platform2d import register_algorithm


@register_algorithm("score_first")
def score_first(session):
    for sweep_index in range(session.config.max_sweeps):
        session.result.sweeps += 1
        for index, waypoint in enumerate(session.coverage_waypoints(sweep_index)):
            session.move_to(waypoint)
            if index % 2 != 1:
                continue
            while session.known_targets():
                choices = sorted(
                    session.known_targets(),
                    key=lambda target: (target.kind != "red",
                                        (target.x - session.pos[0]) ** 2
                                        + (target.y - session.pos[1]) ** 2),
                )
                session.collect(choices[0].ident)
        while session.known_targets():
            choices = sorted(session.known_targets(), key=lambda target: target.kind != "red")
            session.collect(choices[0].ident)
        if session.collected_count == session.expected_target_count:
            return
