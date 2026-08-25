# -*- coding: utf-8 -*-
"""把夜跑的 CSV 汇总成一张能直接下结论的表 + 一份 HTML 报告。

    python3 analyze_night.py                 # 打印汇总 + 生成 results_night/report.html

【看什么】主指标是【送达数】，不是收集数 —— 收进舱不给分，送到区里才给。
副指标：
  · 常规局 / 极端局分开统计（极端局才看得出鲁棒性差别）
  · 送达率的标准差（同一组叶片跑 20 局的离散度，太散说明"靠运气"）
  · 完败局数（delivered == 0）和满分局数（delivered == n）
  · 崩溃/超时局数（ok=0）——这类不能当成 0 分算进平均，要单独列，否则会把
    "程序挂了"和"机构不行"混成一个数。
"""
from __future__ import annotations

import csv
import json
import os
import statistics as st

HERE = os.path.dirname(os.path.abspath(__file__))
NIGHT = os.path.join(HERE, "results_night")
CSV = os.path.join(NIGHT, "runs.csv")


def load():
    if not os.path.exists(CSV):
        raise SystemExit("没有 %s —— 先跑 python3 run_night.py" % CSV)
    with open(CSV, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def num(r, k):
    try:
        return float(r[k])
    except (ValueError, KeyError, TypeError):
        return None


def agg(rows):
    ok = [r for r in rows if r["ok"] == "1"]
    d = [num(r, "delivered") for r in ok]
    c = [num(r, "captured") for r in ok]
    s = [num(r, "score") for r in ok]
    n = [num(r, "n") or 10 for r in ok]
    if not d:
        return None
    return {
        "局数": len(rows), "有效": len(ok), "崩溃/超时": len(rows) - len(ok),
        "送达均值": st.mean(d), "送达标准差": st.pstdev(d) if len(d) > 1 else 0.0,
        "送达中位": st.median(d),
        "收集均值": st.mean(c), "得分均值": st.mean(s),
        "满分局": sum(1 for a, b in zip(d, n) if a >= b),
        "零分局": sum(1 for a in d if a == 0),
        "送达率": st.mean([a / b for a, b in zip(d, n)]),
    }


def main():
    rows = load()
    blades = sorted({r["blade"] for r in rows})
    print("=" * 92)
    print("夜跑汇总　共 %d 局　叶片组 %s" % (len(rows), blades))
    print("=" * 92)
    hdr = "%-12s %-8s %5s %5s %6s %8s %7s %7s %6s %6s" % (
        "叶片", "场景", "局数", "有效", "崩溃", "送达均值", "标准差", "送达率", "满分", "零分")
    table = {}
    for b in blades:
        for sc in ("random", "extreme", "ALL"):
            sub = [r for r in rows if r["blade"] == b and (sc == "ALL" or r["scenario"] == sc)]
            if not sub:
                continue
            a = agg(sub)
            if a:
                table[(b, sc)] = a
    for b in blades:
        print("-" * 92)
        if b == blades[0]:
            print(hdr)
        first = True
        for sc in ("random", "extreme", "ALL"):
            a = table.get((b, sc))
            if not a:
                continue
            nm, first = (b if first else ""), False
            print("%-12s %-8s %5d %5d %6d %8.2f %7.2f %6.0f%% %6d %6d" % (
                nm, sc, a["局数"], a["有效"], a["崩溃/超时"],
                a["送达均值"], a["送达标准差"], 100 * a["送达率"], a["满分局"], a["零分局"]))
    print("=" * 92)
    best = max((k for k in table if k[1] == "ALL"),
               key=lambda k: table[k]["送达均值"], default=None)
    if best:
        a = table[best]
        print("总体最好：%s —— 平均送达 %.2f / 10，送达率 %.0f%%，标准差 %.2f"
              % (best[0], a["送达均值"], 100 * a["送达率"], a["送达标准差"]))
        ex = [k for k in table if k[1] == "extreme"]
        if ex:
            be = max(ex, key=lambda k: table[k]["送达均值"])
            print("极端局最好：%s —— 平均送达 %.2f" % (be[0], table[be]["送达均值"]))
            if be[0] != best[0]:
                print("⚠ 两者不是同一组：常规局最好的那组在极端工况下不是最稳的，"
                      "选型要按你更在意哪一个来定。")
    print()
    print("注意：'崩溃/超时' 的局【没有】计入均值。如果某一组这个数明显偏多，"
          "先查那几局的日志（results_night/logs/），别急着下机构的结论。")

    # ---------- HTML 报告 ----------
    html = ["<!DOCTYPE html><html lang=zh-CN><head><meta charset=utf-8>",
            "<title>夜跑测试报告</title><style>",
            "body{background:#12141a;color:#e8eaf0;font:14px/1.6 system-ui,'PingFang SC',sans-serif;margin:0;padding:24px}",
            "h1{font-size:18px}h2{font-size:13px;color:#8b93a7;text-transform:uppercase;letter-spacing:.07em;margin-top:28px}",
            "table{border-collapse:collapse;margin:10px 0;font-size:13px}",
            "th,td{padding:6px 12px;border-bottom:1px solid #2a2f3d;text-align:right}",
            "th:first-child,td:first-child,th:nth-child(2),td:nth-child(2){text-align:left}",
            "th{color:#8b93a7;font-weight:600}.b{color:#4ec9a5;font-weight:600}",
            ".bar{height:9px;background:#4ec9a5;border-radius:3px;display:inline-block}",
            ".note{color:#8b93a7;font-size:12.5px;max-width:760px}</style></head><body>",
            "<h1>夜跑测试报告</h1>",
            "<p class=note>主指标是<b>送达数</b>（收进舱不给分）。极端局用固定配方："
            "贴墙×2、墙角×2、压在车底×1、叠放×2、目标区边线×1，其余随机。"
            "崩溃/超时的局不计入均值。</p>",
            "<h2>汇总</h2><table><tr><th>叶片</th><th>场景</th><th>局数</th><th>有效</th>"
            "<th>崩溃</th><th>送达均值</th><th>标准差</th><th>送达率</th><th>满分</th><th>零分</th><th></th></tr>"]
    mx = max((a["送达均值"] for a in table.values()), default=1) or 1
    for (b, sc), a in sorted(table.items()):
        html.append("<tr><td%s>%s</td><td>%s</td><td>%d</td><td>%d</td><td>%d</td>"
                    "<td class=b>%.2f</td><td>%.2f</td><td>%.0f%%</td><td>%d</td><td>%d</td>"
                    "<td><span class=bar style='width:%.0fpx'></span></td></tr>"
                    % (" class=b" if sc == "ALL" else "", b, sc, a["局数"], a["有效"],
                       a["崩溃/超时"], a["送达均值"], a["送达标准差"], 100 * a["送达率"],
                       a["满分局"], a["零分局"], 120 * a["送达均值"] / mx))
    html.append("</table><h2>逐局</h2><table><tr><th>叶片</th><th>场景</th><th>seed</th>"
                "<th>收集</th><th>送达</th><th>得分</th><th>用时</th><th>初始位姿</th><th>结果</th></tr>")
    for r in rows:
        html.append("<tr><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td><td>%s</td>"
                    "<td>%s s</td><td>%s</td><td>%s</td></tr>"
                    % (r["blade"], r["scenario"], r["seed"], r["captured"], r["delivered"],
                       r["score"], r["t_end"], r.get("car_pose0", ""), r["why"]))
    html.append("</table></body></html>")
    out = os.path.join(NIGHT, "report.html")
    with open(out, "w", encoding="utf-8") as f:
        f.write("\n".join(html))
    print("HTML 报告：%s" % out)


if __name__ == "__main__":
    main()
