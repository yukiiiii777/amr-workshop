#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
在官方场地上做栅格 A* 路径规划，验证点位连通性并生成可执行路径。

障碍：墙体 + 斜隔板，按车体半径膨胀。
输出：
  · 官方场地_路径示例.json   —— 按技术文件示例顺序 起点→B→A→D→C→终点
  · 各段路径的折线点（mm）+ 每点朝向角
"""

import json
import math
import os
import heapq

from build_official_map import (
    FIELD, FENCE, BAFFLES, PLATFORMS, PLATFORM_DIA,
    START_ZONE, nav_points,
)

# ---------------- 参数 ----------------
RES = 20.0            # 栅格边长 mm
ROBOT_RADIUS = 250.0  # 车体半径 mm（车 600×500，取半径 + 余量）
N = int(round(FIELD / RES))


def seg_blocks_grid(x1, y1, x2, y2, grid, inflate):
    """把一条线段按膨胀后的厚度刷进栅格（mark=True 表示禁行）"""
    # 线段采样 + 圆形盖章
    L = math.hypot(x2 - x1, y2 - y1)
    steps = max(1, int(L / (RES * 0.5)))
    r = inflate / RES
    for k in range(steps + 1):
        t = k / steps
        px = x1 + (x2 - x1) * t
        py = y1 + (y2 - y1) * t
        ci = int(px / RES)
        cj = int(py / RES)
        ri = int(math.ceil(r))
        for di in range(-ri, ri + 1):
            for dj in range(-ri, ri + 1):
                if di * di + dj * dj <= r * r:
                    x = ci + di
                    y = cj + dj
                    if 0 <= x < N and 0 <= y < N:
                        grid[y][x] = True


def circle_blocks_grid(cx, cy, rad, grid, inflate):
    r = (rad + inflate) / RES
    ci, cj = int(cx / RES), int(cy / RES)
    ri = int(math.ceil(r))
    for di in range(-ri, ri + 1):
        for dj in range(-ri, ri + 1):
            if di * di + dj * dj <= r * r:
                x, y = ci + di, cj + dj
                if 0 <= x < N and 0 <= y < N:
                    grid[y][x] = True


def build_grid():
    grid = [[False] * N for _ in range(N)]
    # 外墙单独处理：留出边界膨胀
    # 所有墙体都按车体半径膨胀
    for w in FENCE + BAFFLES:
        seg_blocks_grid(w["a"][0], w["a"][1], w["b"][0], w["b"][1],
                        grid, ROBOT_RADIUS)
    # 平台也是障碍（车不能压上去）
    for k, v in PLATFORMS.items():
        circle_blocks_grid(v["x"], v["y"], PLATFORM_DIA / 2.0, grid, ROBOT_RADIUS)
    # 起始区边界不清除（机器人从这里出发）
    return grid


def nearest_free(grid, x, y):
    ci, cj = int(x / RES), int(y / RES)
    if 0 <= ci < N and 0 <= cj < N and not grid[cj][ci]:
        return ci, cj
    best = None
    for r in range(1, 40):
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                if max(abs(di), abs(dj)) != r:
                    continue
                a, b = ci + di, cj + dj
                if 0 <= a < N and 0 <= b < N and not grid[b][a]:
                    d = di * di + dj * dj
                    if best is None or d < best[0]:
                        best = (d, a, b)
        if best:
            return best[1], best[2]
    return None


def astar(grid, start, goal):
    ci, cj = start
    gi, gj = goal
    if grid[cj][ci] or grid[gj][gi]:
        return None
    openq = [(math.hypot(gi - ci, gj - cj), 0.0, ci, cj)]
    came = {}
    cost = {(ci, cj): 0.0}
    seen = set()
    while openq:
        f, g, x, y = heapq.heappop(openq)
        if (x, y) in seen:
            continue
        seen.add((x, y))
        if (x, y) == (gi, gj):
            path = [(x, y)]
            while (x, y) in came:
                x, y = came[(x, y)]
                path.append((x, y))
            return path[::-1]
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = x + dx, y + dy
                if not (0 <= nx < N and 0 <= ny < N):
                    continue
                if grid[ny][nx]:
                    continue
                # 斜走要求两个相邻格也空（禁止切角）
                if dx and dy and (grid[y][nx] or grid[ny][x]):
                    continue
                ng = g + (math.sqrt(2) if dx and dy else 1.0)
                if ng < cost.get((nx, ny), 1e18):
                    cost[(nx, ny)] = ng
                    came[(nx, ny)] = (x, y)
                    h = math.hypot(gi - nx, gj - ny)
                    heapq.heappush(openq, (ng + h, ng, nx, ny))
    return None


def simplify(pts, tol=25.0):
    """Douglas-Peucker 简化折线"""
    if len(pts) < 3:
        return pts
    a, b = pts[0], pts[-1]
    ax, ay = a; bx, by = b
    dx, dy = bx - ax, by - ay
    L = math.hypot(dx, dy)
    if L < 1e-9:
        dmax, idx = 0.0, 0
    else:
        dmax, idx = 0.0, 0
        for i in range(1, len(pts) - 1):
            px, py = pts[i]
            d = abs(dy * (px - ax) - dx * (py - ay)) / L
            if d > dmax:
                dmax, idx = d, i
    if dmax > tol:
        left = simplify(pts[:idx + 1], tol)
        right = simplify(pts[idx:], tol)
        return left[:-1] + right
    return [a, b]


def main():
    out_dir = os.path.dirname(os.path.abspath(__file__))
    grid = build_grid()
    free = sum(1 for r in grid for c in r if not c)
    print(f"栅格 {N}×{N} = {N*N} 格，可通行 {free} 格 "
          f"({free*100.0/(N*N):.1f}%)")

    pts = {p["name"]: p for p in nav_points()}

    # 技术文件给出的示例顺序
    order = ["起点", "B点", "A点", "D点", "C点", "终点"]

    result = {"order": order, "segments": {}, "all_pairs_paths": {}}
    ok_all = True

    for i in range(len(order) - 1):
        s = pts[order[i]]
        e = pts[order[i + 1]]
        s_cell = nearest_free(grid, s["x"], s["y"])
        e_cell = nearest_free(grid, e["x"], e["y"])
        if not s_cell or not e_cell:
            print(f"  {order[i]} -> {order[i+1]} : 端点无法落在可通行格")
            ok_all = False
            continue
        cells = astar(grid, s_cell, e_cell)
        if not cells:
            print(f"  {order[i]} -> {order[i+1]} : 【不连通】")
            ok_all = False
            continue
        xy = [(c[0] * RES + RES / 2, c[1] * RES + RES / 2) for c in cells]
        xy[0] = (s["x"], s["y"])
        xy[-1] = (e["x"], e["y"])
        sp = simplify(xy, tol=30.0)

        # 每点朝向 = 到下一个点的方位角
        pl = []
        for k, (x, y) in enumerate(sp):
            if k < len(sp) - 1:
                ang = math.degrees(math.atan2(sp[k + 1][1] - y, sp[k + 1][0] - x))
            else:
                ang = pl[-1]["angle"] if pl else 0.0
            pl.append({"x": round(x, 1), "y": round(y, 1),
                       "angle": round(ang, 1)})

        L = sum(math.hypot(xy[k+1][0]-xy[k][0], xy[k+1][1]-xy[k][1])
                for k in range(len(xy)-1))
        key = f"{order[i]}→{order[i+1]}"
        result["segments"][key] = {
            "from": order[i], "to": order[i+1],
            "length_mm": round(L, 0), "waypoints": pl,
        }
        result["all_pairs_paths"][key] = pl
        print(f"  {key:12s} 长度 {L/1000:.2f} m  折线 {len(sp)} 点")

    # 绝对/相对两种格式都写出（与上位机导出一致）
    def to_relative(pl):
        if not pl:
            return []
        out = [{"x": pl[0]["x"], "y": pl[0]["y"], "angle": pl[0]["angle"]}]
        for k in range(1, len(pl)):
            out.append({
                "x": round(pl[k]["x"] - pl[k-1]["x"], 1),
                "y": round(pl[k]["y"] - pl[k-1]["y"], 1),
                "angle": pl[k]["angle"],
            })
        return out

    result["absolute"] = {k: v for k, v in result["all_pairs_paths"].items()}
    result["relative"] = {k: to_relative(v) for k, v in result["all_pairs_paths"].items()}

    p1 = os.path.join(out_dir, "官方场地_路径示例.json")
    json.dump(result, open(p1, "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)
    print("\n已生成:", p1)

    print("\n连通性:", "全部连通" if ok_all else "存在不连通段（见上）")
    return result


if __name__ == "__main__":
    main()
