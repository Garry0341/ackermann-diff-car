"""零第三方依赖高清矢量 SVG 绘图工具（支持时序波形图与 2D 轨迹图）。"""

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence


@dataclass
class Series:
    """单条曲线数据定义。"""
    label: str
    xs: Sequence[float]
    ys: Sequence[float]
    color: str
    dashed: bool = False
    width: float = 2.0


def _escape_xml(text: str) -> str:
    return (
        text.replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
    )


def save_line_chart_svg(
    path: str | Path,
    title: str,
    x_label: str,
    y_label: str,
    series_list: Sequence[Series],
    width: int = 920,
    height: int = 440,
    equal_aspect: bool = False,
    vlines: Sequence[tuple[float, str, str]] = (),
    hlines: Sequence[tuple[float, str, str]] = (),
) -> Path:
    """生成清晰美观、带图例与参考线的矢量 SVG 图表。"""
    out_path = Path(path)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    pad_l, pad_r, pad_t, pad_b = 78, 36, 62, 62
    plot_w = width - pad_l - pad_r
    plot_h = height - pad_t - pad_b

    all_x = [x for s in series_list for x in s.xs]
    all_y = [y for s in series_list for y in s.ys]
    for _, _, _ in ():
        pass
    for val, _, _ in vlines:
        all_x.append(val)
    for val, _, _ in hlines:
        all_y.append(val)

    x_min, x_max = min(all_x), max(all_x)
    y_min, y_max = min(all_y), max(all_y)

    if abs(x_max - x_min) < 1e-6:
        x_min -= 1.0
        x_max += 1.0
    if abs(y_max - y_min) < 1e-6:
        y_min -= 1.0
        y_max += 1.0

    # 适当留白
    dx = (x_max - x_min) * 0.05
    dy = (y_max - y_min) * 0.10
    x_min, x_max = x_min - dx, x_max + dx
    y_min, y_max = y_min - dy, y_max + dy

    if equal_aspect:
        # 保持 X/Y 物理比例一致（用于 2D 车辆轨迹图）
        x_span = x_max - x_min
        y_span = y_max - y_min
        scale = max(x_span / plot_w, y_span / plot_h)
        cx = 0.5 * (x_min + x_max)
        cy = 0.5 * (y_min + y_max)
        x_min = cx - 0.5 * scale * plot_w
        x_max = cx + 0.5 * scale * plot_w
        y_min = cy - 0.5 * scale * plot_h
        y_max = cy + 0.5 * scale * plot_h

    def sx(v: float) -> float:
        return pad_l + (v - x_min) / (x_max - x_min) * plot_w

    def sy(v: float) -> float:
        return pad_t + plot_h - (v - y_min) / (y_max - y_min) * plot_h

    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#ffffff"/>',
        f'<text x="{width/2:.1f}" y="28" text-anchor="middle" font-family="Microsoft YaHei, Segoe UI, sans-serif" font-size="16" font-weight="bold" fill="#1e293b">{_escape_xml(title)}</text>',
        f'<rect x="{pad_l}" y="{pad_t}" width="{plot_w}" height="{plot_h}" fill="#f8fafc" stroke="#cbd5e1" stroke-width="1"/>',
    ]

    # 网格线与刻度
    for i in range(6):
        frac = i / 5.0
        xv = x_min + frac * (x_max - x_min)
        xp = sx(xv)
        lines.append(f'<line x1="{xp:.1f}" y1="{pad_t}" x2="{xp:.1f}" y2="{pad_t+plot_h}" stroke="#e2e8f0" stroke-width="1"/>')
        lines.append(f'<text x="{xp:.1f}" y="{pad_t+plot_h+18}" text-anchor="middle" font-family="Consolas, monospace" font-size="11" fill="#475569">{xv:.2f}</text>')

        yv = y_min + frac * (y_max - y_min)
        yp = sy(yv)
        lines.append(f'<line x1="{pad_l}" y1="{yp:.1f}" x2="{pad_l+plot_w}" y2="{yp:.1f}" stroke="#e2e8f0" stroke-width="1"/>')
        lines.append(f'<text x="{pad_l-8}" y="{yp+4:.1f}" text-anchor="end" font-family="Consolas, monospace" font-size="11" fill="#475569">{yv:.2f}</text>')

    # 坐标轴标题
    lines.append(f'<text x="{pad_l+plot_w/2:.1f}" y="{height-16}" text-anchor="middle" font-family="Microsoft YaHei, Segoe UI, sans-serif" font-size="12" fill="#334155">{_escape_xml(x_label)}</text>')
    lines.append(f'<text x="20" y="{pad_t+plot_h/2:.1f}" text-anchor="middle" transform="rotate(-90 20 {pad_t+plot_h/2:.1f})" font-family="Microsoft YaHei, Segoe UI, sans-serif" font-size="12" fill="#334155">{_escape_xml(y_label)}</text>')

    # 参考竖线/横线
    for vx, vlabel, vcolor in vlines:
        xp = sx(vx)
        lines.append(f'<line x1="{xp:.1f}" y1="{pad_t}" x2="{xp:.1f}" y2="{pad_t+plot_h}" stroke="{vcolor}" stroke-width="1.4" stroke-dasharray="5,4"/>')
        lines.append(f'<text x="{xp+4:.1f}" y="{pad_t+14}" font-family="Microsoft YaHei, Segoe UI, sans-serif" font-size="11" fill="{vcolor}">{_escape_xml(vlabel)}</text>')

    for hy, hlabel, hcolor in hlines:
        yp = sy(hy)
        lines.append(f'<line x1="{pad_l}" y1="{yp:.1f}" x2="{pad_l+plot_w}" y2="{yp:.1f}" stroke="{hcolor}" stroke-width="1.4" stroke-dasharray="5,4"/>')
        lines.append(f'<text x="{pad_l+6}" y="{yp-5:.1f}" font-family="Microsoft YaHei, Segoe UI, sans-serif" font-size="11" fill="{hcolor}">{_escape_xml(hlabel)}</text>')

    # 绘制数据折线（过密时自动抽稀到最多 900 点保持轻量化）
    for s in series_list:
        n = min(len(s.xs), len(s.ys))
        step = max(1, n // 900)
        pts = [f"{sx(s.xs[i]):.1f},{sy(s.ys[i]):.1f}" for i in range(0, n, step)]
        if (n - 1) % step != 0:
            pts.append(f"{sx(s.xs[-1]):.1f},{sy(s.ys[-1]):.1f}")
        dash = ' stroke-dasharray="6,4"' if s.dashed else ""
        lines.append(
            f'<polyline fill="none" stroke="{s.color}" stroke-width="{s.width}"{dash} points="{" ".join(pts)}"/>'
        )

    # 顶部水平图例
    lx = pad_l + 6
    ly = 48
    for s in series_list:
        dash = ' stroke-dasharray="5,3"' if s.dashed else ""
        lines.append(f'<line x1="{lx}" y1="{ly-4}" x2="{lx+20}" y2="{ly-4}" stroke="{s.color}" stroke-width="2.5"{dash}/>')
        lines.append(f'<text x="{lx+26}" y="{ly}" font-family="Microsoft YaHei, Segoe UI, sans-serif" font-size="11.5" fill="#1e293b">{_escape_xml(s.label)}</text>')
        lx += 36 + len(s.label) * 9.5

    lines.append("</svg>")
    out_path.write_text("\n".join(lines), encoding="utf-8")
    return out_path
