# RoboAtlas

机器人学习路线图：一张概念图，每个节点是一段带配音的动画。从正运动学、雅可比讲起，经过质量矩阵、末端质量矩阵，一直到操作空间控制（OSC）和逆运动学（IK）。

约定：全图都在太空里——没有重力、没有摩擦。它们在真机上只是多补几项力矩，不影响算法。

在线浏览：<https://madderscientist.github.io/RoboAtlas/>

## 本地运行

需要 Node.js ≥ 22。

```bash
npm install
npm run dev        # 开发服务器 http://localhost:8090，改代码自动刷新
npm test           # 检查所有节点（格式、依赖关系、每个场景能否画出来）
npm run build      # 类型检查 + 打包到 dist/
```

## 目录结构

```
src/
  main.ts          入口：概念图页（#/）和节点页（#/node/<id>）
  app/             外层：发现节点、画概念图、播放器、配音
  engine/          画图引擎：画布 + KaTeX 公式叠加层、记号约定、数学工具、通用画面元素
  models/          多个节点共用的物理模型和画法（两连杆、棍子、六轴机械臂回放数据）
nodes/
  node.schema.json node.json 的格式定义
  <id>/            一个节点一个目录
    node.json      标题、图上标签、简介、前置节点、场景（时长 + 台词）
    scenes.ts      场景动画
    voice/         可选：预录配音
tests/             Vitest 测试
tools/             生成数据的脚本
```

## 新增一个节点

在 `nodes/` 下新建目录（目录名就是节点 id），放两个文件，不需要在别处登记。

**node.json**

```json
{
  "$schema": "../node.schema.json",
  "title": "雅可比",
  "label": "雅可比 J\n关节速度 → 末端速度",
  "summary": "关节的小动作 → 末端的小动作",
  "requires": ["fk"],
  "scenes": [
    {
      "id": "jacobian",
      "duration": 16,
      "narration": [
        { "at": 0.3, "text": "只让关节一转一点点……" },
        { "at": 5.5, "text": "再只让关节二转一点点……" }
      ]
    }
  ]
}
```

- `requires`：前置节点的 id。概念图上会画一条从前置节点指向本节点的箭头，图的结构完全由它决定。
- `scenes`：按顺序播放。`duration` 是画面时长（秒）；`narration` 里每句台词在第 `at` 秒开始念。台词念不完时，播放器会自动放慢这一段画面。节点有多段场景时，可以给每段加 `name`，显示在分段按钮上。

**scenes.ts**：每个场景导出一个与 `id` 同名的函数，给定时刻 `t` 画出整帧画面（纯函数，所以可以任意拖动进度条）：

```ts
import { caption, header, txt } from "@/engine/draw";
import type { Fig } from "@/engine/fig";
import { fade } from "@/engine/math";
import { arm2Canvas, drawArm2, Q0 } from "@/models/arm2";

export function jacobian(fig: Fig, t: number, T: number, part: string) {
  header(fig, part, "雅可比：关节的小动作 → 末端的小动作");
  drawArm2(arm2Canvas(fig), Q0);
  txt(fig, 0.60, 0.68, "$J_1 = \\partial p / \\partial q_1$", 23, fade(t, 1.0));
  caption(fig, "只让关节 1 转一点点：末端沿红箭头移动。", fade(t, 0.3));
}
```

- 坐标约定同 matplotlib：图坐标 (0, 0) 在左下、(1, 1) 在右上，字号和线宽的单位是 pt。`fig.panel(rect, xlim, ylim)` 建一个数据坐标的子图。
- 文字里 `$...$` 之间是公式，用 KaTeX 渲染。
- 记号会自动套用：向量（$q$、$\tau$、$F$、$v$、$a$、$p$ …）加箭头，矩阵（$J$、$M$、$\Lambda$ …）加粗；带数字或 x/y/z 下标的是分量，保持原样。需要按标量显示时写 `\mathit{v}`。规则见 `src/engine/notation.ts`。

写完运行 `npm test`，会检查格式、依赖是否成环，并把每个场景从头到尾画一遍。

## 配音

播放时优先用预录配音；没有预录的台词（比如刚改过的）用浏览器朗读（Web Speech API），配音下拉框里可以换声音或静音。

预录配音放在 `nodes/<id>/voice/`：`manifest.json` 以台词原文为键，值为 `{ "file": "xxx.mp3", "duration": 秒 }`。台词一改，对不上的句子会自动退回浏览器朗读。

## 数据

六轴机械臂的理想仿真回放数据 `src/models/piper.json` 由 `tools/piper_sim.py` 生成（MuJoCo；机械臂模型来自 InsertAnything 仓库）：

```bash
CUDA_VISIBLE_DEVICES= PYTHONPATH=~/InsertAnything python tools/piper_sim.py
```

## 发布

GitHub Actions 手动发布到 GitHub Pages：仓库 Settings → Pages → Source 选 “GitHub Actions”，然后在 Actions → Deploy to GitHub Pages 里点 “Run workflow”。流程会先跑测试，再构建并发布 `dist/`。

## 依赖

[Vite](https://vite.dev/) · [TypeScript](https://www.typescriptlang.org/) · [Cytoscape.js](https://js.cytoscape.org/) + [cytoscape-dagre](https://github.com/cytoscape/cytoscape.js-dagre)（概念图）· [KaTeX](https://katex.org/)（公式）· [Vitest](https://vitest.dev/)
