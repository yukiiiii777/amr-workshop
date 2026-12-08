#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
官方场地模型（最终版）—— 依据技术文件实景渲染图 + 尺寸图交叉确定

关键判读
--------
技术文件同时给了两张图：
  · 第 8 页  图1「已知参考竞赛场地」——三维实景渲染图
  · 第 24 页 附件1「已知参考竞赛场地尺寸图」——带尺寸标注的平面图

把两张图对照后可以确定场地上有【两类线】，性质完全不同：

  ① 细黑线（平面图上 2~3px、灰度 97；实景图上没有厚度和阴影）
     → 地面区域分隔标线。位置：x ≈ 810 / 2000 / 3190，y ≈ 2010。
       这些线只是把地面划分成区，车可以自由跨越。

  ② 深灰立体块（平面图上双线 5px；实景图有明显厚度和投影）
     → 实体挡板。都是短隔墙或折线形隔墙，端点开放，场地整体连通。

一开始把 ① 也当成墙，结果整块 4×4 场地被切成 6 个互不连通的隔间、
最大连通区只有 3.28m²，机器人一步都走不出去——这与实景图明显矛盾，
所以必须分开处理。

平台
----
实景图上 A~F 与起点都是**圆柱平台**，直径一致。技术文件原文：
「直径 400mm，高度 100mm/300mm/500mm 范围的圆柱平台」。
平面图上 A 300mm / C 500mm 等标注是平台【高度】，不是直径。

坐标
----
画布坐标：原点在场地左下角，x 向右、y 向上，单位 mm，范围 0..4000。
挡板坐标由尺寸图逐像素扫描 + 实景图读数双重校准。
"""

import json
import math
import os

FIELD = 4000.0
PLATFORM_DIA = 400.0

# ---------------------------------------------------------------- 平台
PLATFORMS = {
    "起点": {"x": 2000.0, "y": 340.0,  "height": None,  "note": "起始区内"},
    "A":    {"x": 2000.0, "y": 3800.0, "height": 300.0},
    "B":    {"x": 3600.0, "y": 3800.0, "height": 100.0},
    "C":    {"x": 3500.0, "y": 390.0,  "height": 500.0},
    "D":    {"x": 2050.0, "y": 1930.0, "height": 300.0},
    "E":    {"x": 860.0,  "y": 1380.0, "height": 100.0},
    "F":    {"x": 1080.0, "y": 2985.0, "height": 500.0},
}

START_ZONE = {"x0": 1710.0, "y0": 40.0, "x1": 2292.0, "y1": 636.0}

# ---------------------------------------------------------------- 围栏
FENCE = [
    dict(name="围栏-南", a=(0.0, 0.0),   b=(FIELD, 0.0)),
    dict(name="围栏-北", a=(0.0, FIELD), b=(FIELD, FIELD)),
    dict(name="围栏-西", a=(0.0, 0.0),   b=(0.0, FIELD)),
    dict(name="围栏-东", a=(FIELD, 0.0), b=(FIELD, FIELD)),
]

# ---------------------------------------------------------------- 实体挡板
# 全部取自实景渲染图中的深灰立体块，并与尺寸图双线位置核对。
# 特点：都是短隔墙 / 折线隔墙，端点开放，不封闭任何区域。
BAFFLES = [
    # 左上角斜挡板
    dict(name="挡板-西北斜", a=(60.0, 3840.0),  b=(430.0, 3600.0)),
    # 左上：F 平台左侧折线挡板
    dict(name="挡板-F左竖", a=(1000.0, 2900.0), b=(1000.0, 2450.0)),
    dict(name="挡板-F左斜", a=(1000.0, 2450.0), b=(1300.0, 2260.0)),
    dict(name="挡板-F下横", a=(1300.0, 2260.0), b=(1850.0, 2260.0)),
    dict(name="挡板-F上斜", a=(1000.0, 2900.0), b=(1300.0, 3090.0)),
    dict(name="挡板-F右横", a=(1300.0, 3090.0), b=(1800.0, 3090.0)),
    # 左侧中部斜挡板
    dict(name="挡板-西中斜", a=(0.0, 2560.0),   b=(290.0, 2350.0)),
    # 右上：B 平台左侧折线挡板
    dict(name="挡板-B左斜", a=(2990.0, 3980.0), b=(3160.0, 3620.0)),
    dict(name="挡板-B左竖", a=(3160.0, 3620.0), b=(3160.0, 3450.0)),
    # 右上：中部拐角挡板
    dict(name="挡板-东北竖", a=(3140.0, 3230.0), b=(3140.0, 2620.0)),
    dict(name="挡板-东北横", a=(3140.0, 2620.0), b=(3620.0, 2620.0)),
    # 右侧中部斜挡板
    dict(name="挡板-东中横", a=(3310.0, 1980.0), b=(3670.0, 1980.0)),
    dict(name="挡板-东中斜", a=(3670.0, 1980.0), b=(4000.0, 2240.0)),
    # D 平台折线挡板
    dict(name="挡板-D上斜", a=(1830.0, 2140.0), b=(2030.0, 2340.0)),
    dict(name="挡板-D左竖", a=(1830.0, 2140.0), b=(1830.0, 1770.0)),
    dict(name="挡板-D下斜", a=(1830.0, 1770.0), b=(2030.0, 1570.0)),
    # 左下：E 平台折线挡板
    dict(name="挡板-E上斜", a=(660.0, 1620.0),  b=(940.0, 1900.0)),
    dict(name="挡板-E左竖", a=(660.0, 1620.0),  b=(660.0, 1230.0)),
    dict(name="挡板-E下斜", a=(660.0, 1230.0),  b=(830.0, 1000.0)),
    # 左下角斜挡板
    dict(name="挡板-西南斜", a=(0.0, 430.0),    b=(310.0, 180.0)),
    # 中下：横向长挡板
    dict(name="挡板-南中横", a=(1560.0, 1060.0), b=(2210.0, 1060.0)),
    dict(name="挡板-南中斜", a=(2210.0, 1060.0), b=(2470.0, 1290.0)),
    dict(name="挡板-南中横2", a=(2470.0, 1290.0), b=(2920.0, 1290.0)),
    # C 平台旁斜挡板
    dict(name="挡板-C右斜", a=(3700.0, 250.0),  b=(3950.0, 0.0)),
]

# ---------------------------------------------------------------- 地面标线（非障碍）
# 只作为参考线画在 layout 上，不参与避障
FLOOR_LINES = [
    ("地线-竖1", (810.0, 0.0),  (810.0, FIELD)),
    ("地线-竖2", (2000.0, 0.0), (2000.0, FIELD)),
    ("地线-竖3", (3190.0, 0.0), (3190.0, FIELD)),
    ("地线-横1", (0.0, 2010.0), (FIELD, 2010.0)),
]


# ---------------------------------------------------------------- 导航点
# 技术文件「模块C」：起点 + A/B/C/D + 终点 = 6 个导航点。
# 点位放在平台旁边的通道上（车不能压平台），偏移 350~600mm。
def nav_points():
    pts = [
        dict(name="起点", x=1690.0, y=670.0,  angle=90.0,  is_target=False,
             note="起始区北口，出区位置"),
        dict(name="A点",  x=2000.0, y=3280.0, angle=90.0,  is_target=True,
             note="A平台(高300)南侧520mm"),
        dict(name="B点",  x=2860.0, y=3300.0, angle=0.0,   is_target=True,
             note="B平台(高100)西南侧，B平台左侧有折线挡板"),
        dict(name="C点",  x=2850.0, y=390.0,  angle=0.0,   is_target=True,
             note="C平台(高500)西侧650mm"),
        dict(name="D点",  x=1570.0, y=1930.0, angle=0.0,   is_target=True,
             note="D平台(高300)西侧480mm"),
        dict(name="终点", x=3600.0, y=1100.0, angle=-90.0, is_target=False,
             note="东南空区"),
    ]
    aux = [
        dict(name="P01", x=1400.0, y=1900.0, note="西侧主通道"),
        dict(name="P02", x=2600.0, y=1900.0, note="东侧主通道"),
        dict(name="P03", x=1400.0, y=1500.0, note="西南"),
        dict(name="P04", x=2600.0, y=1500.0, note="东南"),
        dict(name="P05", x=1400.0, y=800.0,  note="南西"),
        dict(name="P06", x=2600.0, y=800.0,  note="南东"),
        dict(name="P07", x=2000.0, y=800.0,  note="南中"),
        dict(name="P08", x=2000.0, y=1600.0, note="中枢"),
        dict(name="P09", x=2000.0, y=2400.0, note="中枢北"),
        dict(name="P10", x=2000.0, y=2900.0, note="中枢北2"),
        dict(name="P11", x=1400.0, y=2600.0, note="西北内"),
        dict(name="P12", x=2600.0, y=2600.0, note="东北内"),
        dict(name="P13", x=600.0,  y=1900.0, note="西通道"),
        dict(name="P14", x=3400.0, y=1900.0, note="东通道"),
        dict(name="P15", x=600.0,  y=900.0,  note="西南内"),
        dict(name="P16", x=2600.0, y=380.0,  note="C平台北"),
        dict(name="P17", x=1400.0, y=3400.0, note="A平台西"),
        dict(name="P18", x=2600.0, y=3400.0, note="A平台东"),
        dict(name="P19", x=3000.0, y=2900.0, note="东北上"),
        dict(name="P20", x=3400.0, y=2900.0, note="东北上2"),
        dict(name="P21", x=600.0,  y=2900.0, note="西北"),
        dict(name="P22", x=2000.0, y=3400.0, note="A平台正南通道"),
        dict(name="P23", x=3400.0, y=1100.0, note="东南下"),
        dict(name="P24", x=3400.0, y=380.0,  note="C平台西"),
    ]
    for p in aux:
        p.setdefault("angle", 0.0)
        p.setdefault("is_target", False)
    pts.extend(aux)
    return pts


def build():
    out_dir = os.path.dirname(os.path.abspath(__file__))
    pts = nav_points()

    point_data = {}
    for p in pts:
        point_data[p["name"]] = {
            "name": p["name"], "x": p["x"], "y": p["y"],
            "angle": p.get("angle", 0.0), "is_target": p["is_target"],
        }

    def as_rect(name, a, b):
        return {"name": name, "type": "rect",
                "x1": a[0], "y1": a[1], "x2": b[0], "y2": b[1]}

    obstacles = []
    obstacles += [as_rect(w["name"], w["a"], w["b"]) for w in FENCE]
    obstacles += [as_rect(w["name"], w["a"], w["b"]) for w in BAFFLES]

    layout_items = [
        {"name": "竞赛场地", "type": "rect", "x1": 0.0, "y1": 0.0,
         "x2": FIELD, "y2": FIELD},
        {"name": "起始区", "type": "rect",
         "x1": START_ZONE["x0"], "y1": START_ZONE["y0"],
         "x2": START_ZONE["x1"], "y2": START_ZONE["y1"]},
    ]
    for k, v in PLATFORMS.items():
        r = PLATFORM_DIA / 2.0
        layout_items.append({"name": f"平台{k}", "type": "circle",
                             "x1": v["x"] - r, "y1": v["y"] - r,
                             "x2": v["x"] + r, "y2": v["y"] + r})
    for n, p0, p1 in FLOOR_LINES:
        layout_items.append({"name": n, "type": "rect",
                             "x1": p0[0], "y1": p0[1],
                             "x2": p1[0], "y2": p1[1]})

    field_cfg = {
        "point_data": point_data,
        "obstacles": obstacles,
        "layout_items": layout_items,
        "robot": {"length": 600.0, "width": 500.0, "angle": 0.0,
                  "front_line_dist": 0.0, "back_line_dist": 0.0,
                  "left_line_dist": 0.0, "right_line_dist": 0.0},
    }
    p1 = os.path.join(out_dir, "官方场地_点位障碍.json")
    json.dump(field_cfg, open(p1, "w", encoding="utf-8"),
              ensure_ascii=False, indent=2)

    p2 = os.path.join(out_dir, "官方场地_点位清单.json")
    json.dump({
        "field": {"w": FIELD, "h": FIELD, "unit": "mm"},
        "platform_diameter": PLATFORM_DIA,
        "platforms": PLATFORMS,
        "start_zone": START_ZONE,
        "points": pts,
        "fence": [{"name": w["name"], "x1": w["a"][0], "y1": w["a"][1],
                   "x2": w["b"][0], "y2": w["b"][1]} for w in FENCE],
        "baffles": [{"name": w["name"], "x1": w["a"][0], "y1": w["a"][1],
                     "x2": w["b"][0], "y2": w["b"][1]} for w in BAFFLES],
        "floor_lines": [{"name": n, "x1": p0[0], "y1": p0[1],
                         "x2": p1[0], "y2": p1[1]} for n, p0, p1 in FLOOR_LINES],
    }, open(p2, "w", encoding="utf-8"), ensure_ascii=False, indent=2)

    print("已生成:", p1)
    print("已生成:", p2)
    print(f"点位 {len(pts)} 个（目标点 4 个）｜实体挡板 {len(BAFFLES)} 段｜"
          f"平台 {len(PLATFORMS)} 个｜地面标线 {len(FLOOR_LINES)} 条")
    return pts


if __name__ == "__main__":
    build()
