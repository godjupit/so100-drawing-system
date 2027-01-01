# SO-100 机械臂绘图系统

[期末论文 PDF](paper/report.pdf) · [LaTeX 源文件](paper/report.tex) · [论文图表与实验数据](paper/data/README.md)

以绘制“小房子”为例，线稿规划先确定整幅图的笔画顺序，SkyDive 则结合双相机画面和控制台状态逐步决定下一次移动。两种上层策略共用轨迹插值、位置补偿、逆运动学和舵机驱动。

![两种上层策略与共享的底层运动控制器](paper/figures/00-layered-control.png)

## 代码与实验

| 内容 | 入口 | 记录 |
| --- | --- | --- |
| 线稿规划 | [使用说明](SO100_marker_drawing_final_20261221/README.md) · [go.py](SO100_marker_drawing_final_20261221/code/go.py) | [绘制记录](SO100_marker_drawing_final_20261221/logs/绘制记录索引.md) · [实验数据](SO100_marker_drawing_final_20261221/data) |
| SkyDive 双相机控制台 | [使用说明](SkyDive_arm_console_20261221/README.md) · [web_control.py](SkyDive_arm_console_20261221/code/web_control.py) · [网页](SkyDive_arm_console_20261221/code/web_control.html) | [真机指令日志](SkyDive_arm_console_20261221/logs/skydive_session_20261221.log) |
| 底层运动控制 | [轨迹与反馈](SO100_marker_drawing_final_20261221/code/plotter.py) · [逆运动学](SO100_marker_drawing_final_20261221/code/ik.py) · [关节控制](SO100_marker_drawing_final_20261221/code/arm.py) | [历史实验脚本](SO100_marker_drawing_final_20261221/code/experiments) |

两个项目保留各自的目录和入口。控制台版本的 `go.py` 增加了 `web` 子命令。两份代码中的 `arm.py`、`drawing.py`、`ik.py`、`kin.py`、`plotter.py` 和 `sts.py` 内容一致。

## 预览与模拟

先按对应项目的使用说明安装依赖。以下两组命令分别从仓库根目录执行。

用缓存里的 SVG 生成小房子路径预览。

```bash
cd SO100_marker_drawing_final_20261221/code
python draw_prompt.py --svg icon_cache/tabler__home.svg --w 60 --h 60
```

启动模拟机械臂控制台。

```bash
cd SkyDive_arm_console_20261221/code
python go.py web --sim
```

项目中的标定文件记录实验时的机械臂、笔具和纸面位置。更换设备或重新固定笔具后，实机运行前需重新确认标定和工作空间。

## 论文

[《基于分层控制架构的机械臂绘图系统设计与实现》](paper/report.pdf) 包含系统架构、两种上层控制方法、运动平滑优化、轨迹跟踪误差控制和实机结果。[图表源文件](paper/figures) 和 [Markdown 稿](paper/实验报告框架.md) 随论文保存。

在装有中文支持和 ElegantPaper 的 TeX 环境中，从仓库根目录执行以下命令。

```bash
cd paper
xelatex report.tex
xelatex report.tex
```

论文中的水平跟踪误差由关节编码器读数和正运动学估算。纸面墨迹另用实拍图核对。SkyDive 实验的首笔可与实拍对照，后续八笔的目标路径由控制台日志重建。
