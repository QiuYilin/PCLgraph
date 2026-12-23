# PCLgraph demo project

这个工程把所有 UI 示例放在同一个工程里，共五张图；`pclgraph-ui-example` 默认打开它：

| 图 | 内容 |
| --- | --- |
| `graph-000` | 完整点云配准（VoxelGrid、ISS3D、NormalEstimation、FPFH、SAC-IA、ICP） |
| `graph-001` | ROI → 聚类容差 → 体素 |
| `graph-002` | 成像 → 空洞 / 飞点去噪 |
| `graph-003` | 薄壁采样与测量 |
| `graph-004` | 两帧保留率与参数适用域 |

配准图使用 `chef.pcd` 生成的 `source.pcd` / `target.pcd`；其余四张使用启动时生成的确定性合成点云。`prepare.txt` 为 `demo`，`--check` 会准备两类数据并逐张运行、逐项断言。每张图在 graph JSON 顶层带一条 `remark`（图备注），在 Explorer 或页签里选中图后显示在辅助侧栏的 **Description** 页签。

## 1. 点云配准

```text
Source Reader -> VoxelGrid -> ISS3D -> NormalEstimation -> Convert(PointNormal -> Normal) -> FPFH ┐
                                                                                                  ├-> SAC-IA -> Transform -> ICP -> Writer
Target Reader -> VoxelGrid -> ISS3D -> NormalEstimation -> Convert(PointNormal -> Normal) -> FPFH ┘
```

- 原始样例：PCL 1.15.1 的 `doc/tutorials/content/sources/alignment_prerejective/chef.pcd`，5092 点，含法线字段；加载时只取 XYZ。
- 仓库不提交 PCD。CMake 默认下载到构建目录：
  - URL：`https://raw.githubusercontent.com/PointCloudLibrary/pcl/pcl-1.15.1/doc/tutorials/content/sources/alignment_prerejective/chef.pcd`
  - SHA256：`a4924fc43c78c07d3fba6a0b7226ccf5c2134ea0a2e3e50d5e65b40c2f09fdfc`
  - 离线覆盖：`-DPCLGRAPH_DEMO_PCD=<本地 chef.pcd>`
  - 下载失败时先设置 `HTTP_PROXY` / `HTTPS_PROXY` 重新 configure，仍失败再用上面的本地覆盖。
- 程序启动时（GUI 和 `--check` 都一样）把样例归一化：
  - 去中心；
  - 最大边长缩放到 1.0；
  - 写 exe 旁的 `source.pcd`。
- `target.pcd` 由 source 按已知刚体变换生成：

```text
target = T(0.10, -0.06, 0.08) * Rz(11°) * Ry(4°) * source
```

`source.pcd`、`target.pcd`、`aligned.pcd` 只出现在构建输出/exe 旁，源码树会被 `.gitignore` 忽略。

两个 Reader 使用显式 `point_type = xyz`，不依赖 PCD 头推断。配准图有 21 条数据边和 21 条控制边；工程没有显式 Start，打开时 taskgraph 会补一个 Start 并连两条入口控制边，运行时有 23 条控制边。`--check` 会验证关键点数量和最终平均最近邻误差。

| 阶段 | 参数 |
| --- | --- |
| VoxelGrid | leaf `0.02 / 0.02 / 0.02`，min_points `1` |
| ISS3D | salient `0.10`，non-max `0.05`，normal `0.10`，border `0.05`，gamma `0.975`，min_neighbors `5` |
| NormalEstimation | `k_search=20`，`radius_search=0` |
| Convert | `input_type=xyznormal`，`output_type=normal` |
| FPFH | `k=10`，bins `11/11/11` |
| SAC-IA | max_iterations `1000`，min_sample_distance `0.05`，nr_samples `3`，k_correspondences `5`，TruncatedError `100` |
| ICP | max_iterations `100`，max_correspondence_distance `0.05`，transformation_epsilon `1e-8`，euclidean_fitness_epsilon `1e-6` |

`NormalEstimation` 输出 `PointNormal`，而 FPFH 的法线输入只接受 `Normal`，所以每路需要一个 `Convert`。这是 PCLgraph 节点类型模型的差异；PCL 官方 C++ 示例直接使用 `pcl::Normal`。

参考输出：Source VoxelGrid 3133 点、Target VoxelGrid 3123 点、关键点 67/63、对齐平均误差约 `0.003`。

## 2. ROI -> 聚类容差 -> 体素

先动 ROI 的原因：ROI 是 O(N) 的裁剪，不改变点间距和尺寸；调聚类容差会把相邻物体重新切开，体素则会改变几何。

- 输入 `roi-in.pcd`：两个 10 cm 方块，间隙 2 cm，点距 5 mm；外圈还有一圈料框点。
- `Inset ROI` 先裁到 `x/y ∈ [-0.12, 0.12]`、`z ∈ [-0.06, 0.06]`，去掉料框。
- `Coarse Cluster` 容差 6 cm：2 cm 间隙也连在一起，`cluster_count = 1`，所以 `Still Stuck` 走 then。
- `Tight Cluster` 容差 1.5 cm，小于 2 cm 间隙：`cluster_count = 2`，紧容差已经够用，`Still Stuck Tight` 走 else，`Tight Cluster Extract` 取最大簇并写 `roi-tight.pcd`。
- 只有紧容差仍粘在一起时才进入 `Voxel Fallback`：leaf 5 mm，不超过最小间隙 20 mm 的 1/3，写 `roi-voxel.pcd`。
- 如果 ROI 后本来就分开，`Still Stuck` 走 else 直接写 `roi-clean.pcd`。

`--check` 断言：粗容差 1 簇、紧容差 2 簇，且 `roi-tight.pcd` 存在。

## 3. 空洞与飞点

空洞是“没有回波”，滤波补不回来；飞点是孤立点，可以先用 z 向门限再交给 SOR 或半径滤波。

- 输入 `denoise-in.pcd`：0.5 m × 0.5 m 平面，点距 5 mm；5% 的 z 向飞点在 `|z| ∈ [0.06, 0.15]`，另有 1% 的带内尖峰。
- `Z Gate`（PassThrough, z ∈ [-0.05, 0.05]）先去掉大幅飞点；带内尖峰留到 SOR。
- `Gate Count` < 5000 时判为空洞：`Hole Branch` 走 then，写 `denoise-hole.pcd`。空洞需要换视角、曝光或多帧，滤波无效。
- 否则 `Hole Branch` 走 else，进入 `SOR`（`mean_k = 30`，`stddev_mul_thresh = 1.0`）。
- `SOR Retention` = SOR 后点数 / Z Gate 后点数。保留率 `>= 0.9` 说明飞点已经降下去，`Retention Branch` 走 then 写 `denoise-sor.pcd`；否则走 else，再用 `RadiusOutlierRemoval`（半径 15 mm，最少 5 邻居）写 `denoise-ror.pcd`。

`--check` 断言：Z Gate 后点数大于 5000、SOR 保留率 `>= 0.9`，且 `denoise-sor.pcd` 存在。

## 4. 薄壁测量

测量类任务不使用体素质心：体素会把两片壁合并成一个质心，读数直接失真。降采样优先 `UniformSampling`，并且 leaf / radius 不超过壁厚的 1/3。

- 输入 `thin-wall-in.pcd`：50 mm × 50 mm 两片平行面，`z = ±1 mm`（总厚 2 mm），点距 0.25 mm。
- `Wall ROI` 裁到壁面内部，`Wall Extent` 在 z 上量出约 2 mm。
- `Thin Wall Compare` 用 `2.1 mm` 作门限：`2 mm < 2.1 mm` 时 leaf 容易超过 1/3，走 then。
- then 分支用 `UniformSampling`（`search_radius = 0.3 mm`）降采样，再量一次厚度，写 `thin-wall-uniform.pcd`。
- else 分支说明当前 leaf 可接受，直接写 `thin-wall-roi.pcd`。
- 这张图刻意没有 `VoxelGrid`：VoxelGrid 只放在定位/分割环节，不放在测量环节。

`--check` 断言：`UniformSampling` 输出非空，且 `thin-wall-uniform.pcd` 存在。

## 5. 数据与参数

点数或保留率变化时，先判断是数据变了还是参数假设破了；不能用一个“自适应”算法把适用域判断糊过去。

- `frame-a-in.pcd` 约 2% 飞点，`frame-b-in.pcd` 约 40% 飞点；两路用同一组 SOR 参数（`mean_k = 30`，`stddev_mul_thresh = 1.0`）。
- `Retention A` / `Retention B` 分别计算 SOR 前后有限点数比；`Compare A` / `Compare B` 用 `>= 0.85` 判断是否仍在参数适用域。
- `BoolAnd` 要求两帧都在域内：是的，`Parameter Domain Branch` 走 then，`Merge` 两帧后写 `frames-merged.pcd`。
- 否则走 else，只写 `frame-b-sor.pcd`，提示先看数据，不要先信旧参数。

`--check` 断言：A 保留率 `>= 0.85`、B 保留率 `< 0.85`，且 `frame-b-sor.pcd` 存在。

本轮只做全局点数和保留率。“按距离分段统计”需要按距离分桶的离线分析，属于下一步，不用自适应算法顶替适用域判断。

## 数据与验证

- `examples/ui/troubleshooting_data.cpp` 用固定随机种子生成排查用的合成点云；点距、间隙和飞点比例都写在常量旁，阈值同时写进 graph JSON。
- Reader 显式 `point_type = PointXYZ`（索引 1），不依赖文件头推断。
- 每个数据边都有控制路径；两条分支各接自己的 Writer，不做隐式合流。
- `pclgraph-ui-example --check` 默认打开本工程：运行五张图，验证配准误差和四个排查分支。`chef.pcd` 缺失时跳过配准图和配准断言，但仍运行四张排查图。
- 调数据时必须同时调 graph JSON 和 `--check` 阈值，否则分支断言会失效。
- 生成的 `*.pcd` 只出现在构建输出/exe 旁，源码树由 `.gitignore` 忽略。

## 与官方配准样例的关系

这是 PCL 官方 `template_alignment`（SAC-IA + FPFH）的**关键点变体**：

- 官方样例：VoxelGrid → NormalEstimation → FPFH → SAC-IA，不使用关键点。
- 本 demo：在 VoxelGrid 之后加 ISS3D，只在关键点上算法线和 FPFH，再送 SAC-IA；最后用 ICP 精配准。
- 官方 `alignment_prerejective` 使用 `SampleConsensusPrerejective`，PCLgraph 当前没有对应节点；本 demo 不复刻它。
