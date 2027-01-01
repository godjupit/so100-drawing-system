# SO-100 机械臂马克笔绘图：最终代码与项目记录（2026-12-21）

输入一句中文（如“小房子”）→ 搜索线稿图标得到图片 → 转成笔画 → 标定后由 SO-100 机械臂夹马克笔画在纸上。

## 目录

```
SO100_marker_drawing_final_20261221/
├─ README.md                    本文件
├─ code/                        最终代码（可直接运行，所有核心模块放在同一层，互相按文件名导入）
│  ├─ go.py                     ★ 一键入口：自检 / 标定 / 画图 / 回休息位
│  ├─ 房子命令.md                10 种房子的绘制命令
│  ├─ pen_cal.json              最终标定（12-21 最后一次绑笔）
│  ├─ taught_pose.json, ladder_last.json   最后一次示教姿态、深度阶梯记录
│  ├─ icon_cache/               已下载的线稿图标（离线可用）
│  └─ experiments/              过程中用过的诊断/对比实验脚本（历史记录，见下表）
├─ data/
│  ├─ runs/                     每次规划/绘制：预览图、图案、编码器日志（见 logs/绘制记录索引.md）
│  ├─ 2026-11-29_30_early_tests/  早期实验数据（跟踪对比、增益、找纸面、猫、方框圆、笑脸、房子）
│  ├─ 2026-12-20_drag_test/     纸面摩擦拖拽诊断数据
│  └─ calibration_history/      每次重新标定前自动备份的标定文件
└─ logs/
   ├─ 项目时间线与实验记录.md     ★ 写报告用：分阶段过程、问题诊断、定量结果、最终参数
   └─ 绘制记录索引.md            每次绘制的内容、落笔高度、跟踪误差
```

## 环境

- Windows，Python 3.13；机械臂接 COM3（CH343，1 Mbps），舵机 ID 1–6，bambot 标定已写入舵机。
- 第三方库（括号内为开发时版本）：`pyserial`(3.5) `numpy`(2.4) `scipy`(1.17) `requests`(2.32) `svgelements`(1.9)
  `scikit-image`(0.26) `opencv-python`(5.0) `pillow`(12.1) `matplotlib`(3.10，仅预览/绘图脚本)

```
pip install pyserial numpy scipy requests svgelements scikit-image opencv-python pillow matplotlib
```

## 使用方法（在 `code/` 目录下运行）

重新绑笔后的标定（4 步，然后画一张方框加圆检查）：

```
python go.py free                  放松关节 1-5（先扶住），夹爪锁在当前开度
python go.py teach                 笔垂直、笔尖轻触纸面、扶住，按回车锁定 -> 自动算笔尖偏移和姿态，旋转归零
python go.py ladder                画 10 条测试短线，每条深 1.5 mm
python go.py setz 8 --first 5      第 8 条开始清晰连续、第 5 条开始有墨 -> 自动定纸面和落笔高度
python go.py draw square --scale 2 画 80 mm 方框加圆；若整体歪了：python go.py rot <角度> 或 rot --by <角度>
```

日常：

```
python go.py check                         只读自检（不动臂）
python go.py draw "小房子"                  文字 -> 图标候选 -> 预览 -> 确认 -> 画 -> 回休息位
python go.py draw "小房子" --icon tabler:home   固定用某个图标
python go.py draw house2                   内置图：smiley / square / house / house2 / house3
python go.py draw --image a.png            任意图片；--svg a.svg 任意 SVG
python go.py press -0.5                    落笔轻 0.5 mm（正数更深）
python go.py rest                          抬笔、回休息位、放松关节 1-5
```

画的过程中出任何错误或按 Ctrl+C，都会自动抬笔并回休息位。`draw` 的常用选项见 `python go.py draw -h`。

## 代码结构

| 层次 | 文件 | 作用 |
|---|---|---|
| 舵机通信 | `sts.py` | STS3215 串口协议：读写位置、速度、扭矩、温度、电压 |
| | `arm.py` | 6 个舵机的机械臂封装：上电不跳动的使能、按 50 Hz 流式发送目标、负载/温度看门狗 |
| 运动学 | `kin.py`, `so100_bambot.urdf` | 由 URDF 计算正运动学 |
| | `ik.py` | 笔尖逆运动学（固定夹爪俯仰 `pitch_sum` 和手腕旋转），读写 `pen_cal.json` |
| 绘图控制 | `plotter.py` | 落笔/行笔/抬笔；编码器 + 正运动学外环修正 XY；落/抬笔慢速区、收笔停顿、落笔下探 |
| | `drawing.py` | 图案（mm）转机械臂坐标、转角断笔、闭合重叠、笔画排序、绘制并记录日志 |
| | `rest.py` | 回休息位并放松关节 |
| | `probe2.py` | 手腕扭矩限制常量 `WRIST_TL` 和早期找纸面函数（`drawing.py` 依赖） |
| 标定 | `teach_pose.py`, `depth_ladder.py` | 示教姿态、深度阶梯（`go.py teach/ladder` 调用） |
| 文字→图片→笔画 | `text2pic.py` | 中文关键词 → 英文 → Iconify 线稿图标搜索、排序、缓存 |
| | `pic2strokes.py` | SVG/位图 → 折线；缩放、简化、拼接、预览 |
| | `draw_prompt.py` | 早期的全流程脚本（`go.py draw` 取代了它，仍可用） |
| 图案 | `smiley.py`, `house.py`, `house_detail.py`, `square_circle.py` | 笑脸、手工房子、细节房子 house2/house3、方框加圆 |
| 一键入口 | `go.py` | 以上全部的命令行封装 |

`experiments/`（历史实验，部分脚本按当时的标定写的，不一定适用当前标定；运行时在 `code/` 下执行
`$env:PYTHONPATH='.'; python experiments\xxx.py`，**这些脚本会直接动机械臂**）：

| 脚本 | 用途 |
|---|---|
| `scan.py` | 只读扫描舵机 |
| `track_test.py`, `track_test2.py`, `track_test3.py` | 开环 vs 闭环跟踪、速度曲线对比 |
| `gain_test.py` | 舵机内部 PID 增益试验（结论：保持出厂 P32 I0） |
| `star_test.py`, `star_test2.py` | 五角星 A/B 测试、连续 vs 分段 |
| `probe.py`, `probe_coarse.py`, `friction_probe.py`, `wrist_probe.py`, `calibrate_plane.py` | 各种“自动找纸面”尝试（结论：胶带绑笔后不可靠，改用深度阶梯） |
| `ladder.py`, `ladder2.py` | 早期深度阶梯 |
| `goto_hover.py` | 移到纸面上方悬停 |
| `lift_test.py` | 空中测试收笔冲出量，选定收笔停顿和抬笔增益 |
| `diag_drag.py` | 纸面摩擦拖拽诊断（同时记录手腕旋转和夹爪编码器） |
| `cat.py` | 早期手工设计的猫 |

## 最终状态和注意事项

- 最终标定是 12-21 最后一次绑笔（橙色笔）：落笔 −51.5 mm、旋转 0°。重新绑笔后必须重新走标定 4 步。
- 夹爪要一直保持在示教时的刻度（笔粘在活动夹片上，夹爪一动笔的角度就变）。
- 纸四角用胶带贴牢，纸边对齐桌边；绘图区离底座约 13–22 cm，纸要盖住这一片。
- 不用时盖上笔帽；机械臂长时间不用会塌到限位外，上电时会被拉回，有一下小跳动。
- 已知未解决：绘图区扩大后近处和远处的落笔深浅差约 3 mm（详见 `logs/项目时间线与实验记录.md` 第 5 节）。
