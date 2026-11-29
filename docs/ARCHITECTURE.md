# 架构说明

MyCAM 的分层目标很明确：**核心算法不依赖 GUI 和重依赖**，因此可以脱离 Qt / OpenCASCADE 单独编译与测试。

---

## 分层

```
┌─────────────────────────────────────────────┐
│  app         MainWindow, GCodeHighlighter   │  Qt
├─────────────────────────────────────────────┤
│  render      ContourPreview (2D)            │  Qt
│              OcctViewer  (3D)               │  Qt + OCCT
├─────────────────────────────────────────────┤
│  geometry    StepImporter, ContourExtractor │  OCCT
├─────────────────────────────────────────────┤
│  gcode       GCodeWriter, GCodeValidator    │  无
├─────────────────────────────────────────────┤
│  toolpath    ContourToolpath                │  Clipper2
├─────────────────────────────────────────────┤
│  model       Tool.h                         │  无
└─────────────────────────────────────────────┘
```

**依赖只能向下。** `model` 是最底层，一个 `#include` 都没有（除标准库）。

---

## 数据流

```
              ┌──────────────┐
              │  STEP 文件   │
              └──────┬───────┘
                     │ StepImporter（OCCT）
                     ▼
              ┌──────────────┐     「X,Y 文本」
              │ContourLoop[] │◄──── MainWindow 直接解析
              │ 外环 + 内环  │
              └──────┬───────┘
                     │ ContourExtractor：选最大外环、归一绕向
                     ▼
              ┌──────────────┐
              │   Contour    │  std::vector<Point2>
              └──────┬───────┘
                     │ ContourToolpath：偏置 + 分层
                     ▼
              ┌──────────────┐
              │ 刀心点 + 标注 │  AnnotatedToolpath
              │ Rapid/Plunge │  每个点带运动类型
              │      /Cut    │
              └──────┬───────┘
                     │
        ┌────────────┴────────────┐
        ▼                         ▼
┌──────────────┐          ┌──────────────┐
│ GCodeWriter  │          │  预览 / 3D   │
│  → G 代码    │          │  → 画面      │
└──────┬───────┘          └──────────────┘
       │
       ▼
┌──────────────┐
│GCodeValidator│  静态检查
└──────────────┘
```

---

## 关键设计决策

### 1. 运动类型显式标注，不靠几何推断

`PathPoint` 带着 `Motion`（`Rapid` / `Plunge` / `Cut`）：

```cpp
struct PathPoint
{
    Point3 pos;
    Motion motion;   // G00 / G01 下刀 / G01 切削
};
```

**为什么重要**：两个轮廓之间「Z 不变、XY 变化」的移动，在几何上和切削移动**完全一样**。

早期版本靠「Z 是否变化」猜运动类型，结果把空行程输出成了 `G01` —— 刀具会以进给速度横穿工件。

现在 `GCodeWriter` 和预览都直接读 `Motion`，不猜。

### 2. `model` 层零依赖

`Tool.h` 里放了：

- `Point2` / `Point3` / `Contour` / `Toolpath`
- 向量运算、面积、绕向归一、去重
- `pointInPolygon` / `segmentHitsPolygon`
- `planZLevels`（分层规划）
- `Motion` 枚举

**收益**：整个 `tests/` 工程不需要 Qt、不需要 OCCT，`cmake --build` 30 秒出结果。

### 3. 偏置算法双实现

```cpp
#ifdef MYCAM_HAS_CLIPPER2
    // Clipper2 InflatePaths：稳健，凹轮廓正确，可分裂成多段
#else
    // 手写斜接：只对凸轮廓正确
#endif
```

**为什么保留手写版**：Clipper2 是可选依赖，项目在没有它时仍应能编译，方便裁剪。

**默认开启**，因为手写版在凹轮廓上的结果是错的。

### 4. 3D 视图不用 `QOpenGLWidget`

`OcctViewer` 继承 `QWidget`，并设置：

```cpp
setAttribute(Qt::WA_PaintOnScreen, true);
setAttribute(Qt::WA_NativeWindow, true);
```

**原因**：`QOpenGLWidget` 渲染到离屏 FBO 再 blit 到屏幕，**会覆盖 OCCT 直接画进窗口的内容**，结果是全黑。

用普通 `QWidget` + 原生窗口，OCCT 独占这块区域，Qt 不参与绘制。

### 5. 安全高度兜底

```cpp
const double rapidZ = std::max(params.safeZ, params.stockTopZ) + params.retractClearance;
```

**如果用户把安全高度设得比毛坯顶面还低**（例如顶面 Z=10、安全高度 Z=5），抬刀点会被夹到 `Z=11`。

否则刀具会在材料内部做快速移动 —— **这是撞断刀具最常见的原因**。

---

## 模块详解

### `toolpath/ContourToolpath`

| 方法 | 用途 |
|---|---|
| `offsetContour(c, d)` | 单条偏置，取最大结果 |
| `offsetContourMulti(c, d)` | 保留所有分裂结果 |
| `subtractIslands(c, islands)` | Clipper2 布尔差分 |
| `generate(c, tool, p, side)` | 单轮廓刀路 |
| `generateOuterAndHoles(...)` | 外轮廓 + 孔 |
| `generatePocket(c, tool, p, ratio)` | 挖腔（同心环） |
| `generatePocketAvoiding(c, islands, ...)` | 挖腔 + 避让孔 |
| `countPocketLoops(...)` | 预估圈数（界面反馈用） |

**挖腔的环生成**：

```
loop[0] = offset(轮廓, -(刀具半径 + 余量))     ← 贴壁
loop[k] = offset(loop[k-1], -步距)             ← 逐圈向内
直到 offset 返回空
```

**避让孔**：每圈先用孔（向外膨胀刀具半径）做布尔差分，剩下的片段独立下刀 → 走 → 抬刀。

### `gcode/GCodeValidator`

只做静态检查，不模拟材料去除：

| 检查 | 触发条件 |
|---|---|
| `RAPID_THROUGH_STOCK` | `G00` 且**只**改 XY，且当前 Z 低于毛坯顶面 |
| `BELOW_FLOOR` | Z 低于设定底面 |
| `OUT_OF_BOUNDS` | XY 超出轮廓包围盒（含刀半径） |
| `NO_FEED` | `G01` 前没有 `F` 字 |

**设计取舍**：`RAPID_THROUGH_STOCK` 只在 **Z 不变** 时报，因为 `G00 X.. Y.. Z..`（同时抬刀+定位）是正常模式。

### `geometry/StepImporter`

```
STEPControl_Reader::ReadFile
   ↓ TransferRoots / OneShape
TopoDS_Shape
   ↓ 遍历 Face，取法向 = ±Z 的平面
水平面 → BRepTools::OuterWire → 外环
       → 其余 Wire          → 孔
   ↓ BRepTools_WireExplorer 按连接顺序遍历边
       （TopExp_Explorer 顺序不保证，会导致折线乱穿）
   ↓ 每边按其 Orientation 决定正/反序采样
2D 折线
```

---

## 构建开关的作用

| 开关 | ON 时编译 | OFF 时 |
|---|---|---|
| `MYCAM_ENABLE_OCCT` | `geometry/*`、`render/OcctViewer` | 只能用坐标文件；无 3D |
| `MYCAM_ENABLE_CLIPPER2` | `third_party/clipper2/src/*` | 手写偏置、粗粒度避让 |

两者独立，可以任意组合。

---

## 测试策略

| 目标 | 内容 |
|---|---|
| `cam_test` | 断言式自测，退出码表示结果；可在 CI 中直接运行 |
| `offset_stress` | 打印型诊断，用于观察凹轮廓偏置行为（不判失败） |

**新增算法时先补测试，再改实现。** 偏置算法在接入 Clipper2 前后都跑过同一组用例，靠这个确认行为没有回归。