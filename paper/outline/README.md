# SO-100 机械臂绘图系统（大纲）

[五页 PDF](main.pdf) · [Word 大纲](论文文字版（大纲）.docx) · [LaTeX 主文件](main.tex)

这是保留五章结构的论文大纲。第 3 页介绍系统设计与运动控制，第 4 页展示深度阶梯标定和圆周跟踪误差，第 5 页展示两组绘图实拍及结论。完整报告仍在 [report.tex](../report.tex)。

## 编译

在 Overleaf 选择 XeLaTeX 编译器，主文件为 `main.tex`。上传时保留同目录的 `elegantpaper.cls`、`latexmkrc` 和 `figures/`。本地可在此目录运行两次 `xelatex main.tex`，使图表引用生效。

大纲与完整报告沿用同一套 [ElegantPaper](https://github.com/ElegantLaTeX/ElegantPaper) 模板及字体设置。图 1 来自[圆周跟踪记录](../data/README.md)。图 2 和图 3 的行笔画面分别取自 1821824521.mp4 第 76 秒和 1958982546.mp4 第 42 秒，纸面特写取自项目原图。SkyDive 的实拍仅验证首笔。
