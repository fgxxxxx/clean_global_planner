# BCD 方向模式参数说明

`CoveragePlanner::planner()` 支持通过 ROS 参数 `bcd_direction_mode` 控制 BCD 覆盖路径规划方向模式。这个参数不会改变 `planner(const cv::Mat&, int, int)` 的函数签名，也不会影响外层调用链。

## 支持的取值

- `auto`：默认模式。先在原图方向规划一次，再将地图顺时针旋转 90 度规划一次，随后把旋转方向路径映射回原图坐标，并按现有 `isBetterPlanningResult()` 规则自动选择更优结果。
- `original`：强制只使用原图方向规划，不执行旋转规划，也不做双方向比较。
- `rotated_90`：强制只使用顺时针 90 度旋转图规划。规划成功后，会通过 `transformRotatedPathToOriginal()` 将路径映射回原图坐标，再返回最终路径。

如果参数值不是 `auto`、`original`、`rotated_90`，程序会打印 `ROS_WARN`，并自动回退到 `auto`。

## 参数读取优先级

代码会按下面顺序读取参数：

1. 先读取 `~bcd_direction_mode`，默认值为 `auto`
2. 再读取 `~clean_global_planner/bcd_direction_mode`，如果存在，则覆盖前一个值

这样可以兼容两种常见写法：直接放在节点私有命名空间下，或放在 `clean_global_planner` 子命名空间下。

## launch 文件示例

直接设置私有参数：

```xml
<param name="bcd_direction_mode" value="auto" />
```

设置在 `clean_global_planner` 子命名空间下：

```xml
<param name="clean_global_planner/bcd_direction_mode" value="rotated_90" />
```

如果两个参数同时存在，`clean_global_planner/bcd_direction_mode` 优先级更高。

## rosparam 示例

```bash
rosparam set /your_node_name/bcd_direction_mode original
rosparam set /your_node_name/clean_global_planner/bcd_direction_mode rotated_90
```

其中 `/your_node_name` 需要替换为实际节点的私有命名空间。

## 预期日志

### auto

```text
[BCD Direction Mode] mode: auto
[Phase1] Starting dual-direction coverage path planning.
[Phase1][original] Starting single direction planning.
[Phase1][rotated_90] Starting single direction planning.
[Selected Direction]
selected: original 或 rotated_90
reason: fewer breakpoints / fewer duplicates / fewer total_direction_turns / ...
[Final Path In Original Map]
```

### original

```text
[BCD Direction Mode] mode: original
[Phase1] Starting original-direction coverage path planning.
[Phase1][original] Starting single direction planning.
[Selected Direction]
selected: original
reason: forced by bcd_direction_mode
[Final Path In Original Map]
```

这个模式下不会出现 `rotated_90` 的规划执行日志。

### rotated_90

```text
[BCD Direction Mode] mode: rotated_90
[Phase1] Starting rotated_90-direction coverage path planning.
[Phase1][rotated_90] Starting single direction planning.
[Selected Direction]
selected: rotated_90
reason: forced by bcd_direction_mode
[Final Path In Original Map]
```

这个模式下不会出现 `original` 的规划执行日志。最终返回路径已经映射回原始地图坐标。

### 非法值

```text
[BCD Direction Mode] invalid mode: invalid, fallback to auto
[BCD Direction Mode] mode: auto
```

随后会按 `auto` 模式执行双方向规划和自动选择。
