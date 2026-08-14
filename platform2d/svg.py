"""把单局结果画成不依赖第三方库的 SVG 俯视图。"""

from __future__ import annotations

from html import escape
from pathlib import Path

from .core import EpisodeResult, PlatformConfig, Target


def write_svg(path: str | Path, result: EpisodeResult, targets: list[Target],
              cfg: PlatformConfig) -> Path:
    out = Path(path)
    out.parent.mkdir(parents=True, exist_ok=True)
    scale, pad = 300.0, 45.0
    width = cfg.arena_length_m * scale + 2 * pad
    height = cfg.arena_width_m * scale + 2 * pad

    def xy(point):
        return (pad + (point[0] + cfg.arena_length_m / 2) * scale,
                pad + (cfg.arena_width_m / 2 - point[1]) * scale)

    route = " ".join(f"{x:.1f},{y:.1f}" for x, y in map(lambda e: xy(e.position), result.events))
    items = []
    for target in targets:
        x, y = xy(target.pos)
        color = "#d62828" if target.kind == "red" else "#f4b400"
        shape = (f'<rect x="{x-4:.1f}" y="{y-4:.1f}" width="8" height="8" fill="{color}"/>'
                 if target.kind == "red" else
                 f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" fill="{color}"/>')
        items.append(shape + f'<text x="{x+7:.1f}" y="{y-7:.1f}" font-size="11">{target.ident}</text>')
    sx, sy = xy(cfg.start)
    dx, dy = xy(cfg.depot)
    title = escape(f"{result.algorithm} | seed={result.seed} | "
                   f"{result.collected}/{result.target_count} | {result.time_s:.1f}s")
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" width="{width:.0f}" height="{height:.0f}" viewBox="0 0 {width:.0f} {height:.0f}">
<rect width="100%" height="100%" fill="#f7f7f5"/>
<text x="{pad}" y="25" font-family="sans-serif" font-size="16" font-weight="bold">{title}</text>
<rect x="{pad}" y="{pad}" width="{cfg.arena_length_m*scale}" height="{cfg.arena_width_m*scale}" fill="#fff" stroke="#633974" stroke-width="6"/>
<rect x="{pad}" y="{pad+(cfg.arena_width_m-cfg.zone_size_m[1])*scale}" width="{cfg.zone_size_m[0]*scale}" height="{cfg.zone_size_m[1]*scale}" fill="#72a8d4" opacity="0.65"/>
<polyline points="{route}" fill="none" stroke="#146c94" stroke-width="2.2" opacity="0.82"/>
{''.join(items)}
<circle cx="{sx:.1f}" cy="{sy:.1f}" r="6" fill="#198754"/><text x="{sx+8:.1f}" y="{sy+4:.1f}" font-size="12">START</text>
<circle cx="{dx:.1f}" cy="{dy:.1f}" r="6" fill="#6f42c1"/><text x="{dx+8:.1f}" y="{dy+4:.1f}" font-size="12">DEPOT</text>
</svg>'''
    out.write_text(svg, encoding="utf-8")
    return out
