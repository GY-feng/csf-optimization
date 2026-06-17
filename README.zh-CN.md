# 高性能布料模拟点云地面滤波

语言：[English](README.md) | **简体中文**

本仓库是 Cloth Simulation Filter（CSF）的高性能优化版本，面向大规模机载 LiDAR / 点云地面点提取任务。

在一组包含 **10 个 LAS 文件、总计 548.8M 点** 的测试中，优化后的 GPU 流水线将包含 LAS 输出在内的端到端运行时间从 **7061.194 s** 降低到 **285.578 s**：

| 版本 | 端到端耗时 | 相较原始版本加速 | 相较 OpenMP 加速 |
|---|---:|---:|---:|
| 原始 CSF，关闭 OpenMP | 7061.194 s | 1.00x | - |
| 原始 CSF + OpenMP | 2517.762 s | 2.80x | 1.00x |
| 优化后 GPU 流水线 | 285.578 s | **24.73x** | **8.82x** |

测试参数：同一组 10 个 LAS 文件，`cloth_resolution=0.1`，`bSloopSmooth=false`，`time_step=0.5`，`class_threshold=0.05`，`rigidness=1`，`iterations=500`，计时口径为包含 LAS 写出的端到端耗时。实际加速效果会受到 GPU、CPU、存储、点云形状和 CSF 参数影响。

## 优化内容

原始算法的主要耗时集中在迭代式布料模拟循环中，尤其是约束求解阶段。本实现围绕这个瓶颈做了三类优化：

1. **AoS 到 SoA 的数据布局重构**
   - 原始版本将粒子存为 `Particle` 对象。
   - 优化路径将热路径字段拆成连续数组，例如 `pos_y[]`、`old_y[]`、`movable[]` 和高度缓存。
   - 这种布局更利于缓存访问，也更适合映射到 CUDA kernel。

2. **指针邻接表改为 CSR-style adjacency**
   - 原始版本通过指针列表维护粒子邻居关系。
   - 优化路径使用紧凑的下标数组存储邻接关系。
   - 这样可以减少 pointer chasing，并让 GPU kernel 使用规则的数组下标访问。

3. **CPU 模拟迁移到 GPU kernel**
   - Verlet 积分、分色约束求解、碰撞处理、MaxDiff 归约和点分类可以在 CUDA 上执行。
   - 约束求解采用 colored scheduling，保证同一个 kernel 内被处理的约束不会同时写同一个粒子端点。

实现中保留了 legacy CPU 路径。GPU 加速需要显式开启，并且必须使用 CUDA build。

## 仓库结构

```text
.
|-- CMakeLists.txt
|-- LICENSE.txt
|-- MANIFEST.in
|-- pyproject.toml
|-- setup.py
|-- src/              C++ 核心、SoA 后端、CUDA 后端
|-- python/CSF/       Python/SWIG 包装
`-- CSFDemo/          C++ demo 输入和可执行目标
```

## 环境要求

基础要求：

- Python 3.9+
- 支持 C++11 的编译器
- `numpy`
- `laspy`
- 用于 CUDA 执行的 NVIDIA GPU
- 带 `nvcc` 的 CUDA Toolkit

## 安装：CPU 版本

可以先创建一个独立环境：

```bash
conda create -n csf-hpc python=3.11 -y
conda activate csf-hpc
```

安装依赖和本包：

```bash
python -m pip install -U pip setuptools wheel numpy laspy
python -m pip install -e . --no-build-isolation
```

默认情况下，如果编译器支持 OpenMP，构建时会自动启用 OpenMP。

如果需要关闭 OpenMP：

```bash
CSF_DISABLE_OPENMP=1 python -m pip install -e . --no-build-isolation --force-reinstall
```

Windows PowerShell 写法：

```powershell
$env:CSF_DISABLE_OPENMP = "1"
python -m pip install -e . --no-build-isolation --force-reinstall
```

## 安装：CUDA 版本

先安装 CUDA Toolkit，并确认 `nvcc` 可用：

```bash
nvcc --version
```

然后启用 CUDA 构建：

```bash
CSF_ENABLE_CUDA=1 CSF_CUDA_ARCH=sm_89 python -m pip install -e . --no-build-isolation --force-reinstall
```

`CSF_CUDA_ARCH` 应根据实际 GPU 设置。例如 `sm_75`、`sm_86`、`sm_89`。如果不确定，可以先省略，让 `nvcc` 使用默认行为。

## Python 使用示例

最小 LAS 示例：

```python
import json
import numpy as np
import laspy
import CSF

las = laspy.read("input.las")
xyz = np.vstack((las.x, las.y, las.z)).T.astype(np.float64)

csf = CSF.CSF()

# 标准 CSF 参数。
csf.params.bSloopSmooth = False
csf.params.cloth_resolution = 0.1
csf.params.class_threshold = 0.05
csf.params.time_step = 0.5
csf.params.rigidness = 1
csf.params.interations = 500

csf.setPointCloud(xyz)

ground = CSF.VecInt()
non_ground = CSF.VecInt()
csf.do_filtering(ground, non_ground)

print("ground:", len(ground))
print("non_ground:", len(non_ground))
print(json.loads(csf.getLastProfileJson()))
```

CUDA 构建后，可以启用优化 GPU 路径：

```python
csf.configureOptimization(
    True,   # memory optimized
    True,   # SoA backend
    True,   # GPU enabled
    True,   # GPU simulation
    True,   # GPU classification
    False,  # GPU rasterization, not supported in this version
    0       # CUDA device id
)
```

重要说明：

- SoA/GPU 路径主要面向 `bSloopSmooth=false`。
- 当前版本未开启 GPU rasterization。
- 如果请求 `gpu_enabled=true` 但没有使用 CUDA build，库会直接报错，不会静默回退。

## 写出 LAS 文件

库本身返回 ground / non-ground 点索引。可以用 `laspy` 写出 LAS：

```python
ground_idx = np.asarray(list(ground), dtype=np.int64)
non_ground_idx = np.asarray(list(non_ground), dtype=np.int64)

ground_las = laspy.LasData(las.header)
ground_las.points = las.points[ground_idx]
ground_las.write("ground.las")

non_ground_las = laspy.LasData(las.header)
non_ground_las.points = las.points[non_ground_idx]
non_ground_las.write("non_ground.las")
```

## C++ 构建

CPU 构建：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

构建 demo：

```bash
cmake -S . -B build -DBUILD_DEMO=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

CUDA 构建：

```bash
cmake -S . -B build-cuda -DCSF_ENABLE_CUDA=ON -DCSF_ENABLE_OPENMP=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-cuda --config Release
```

## 性能分析

执行 `do_filtering` 后，可以读取 profiling 数据：

```python
profile = json.loads(csf.getLastProfileJson())
```

profile 包含以下字段：

- `backend`
- `cloth_width`、`cloth_height`、`particle_count`
- `bounding_box_ms`
- `cloth_init_ms`
- `rasterization_ms`
- `simulation_ms`
- `verlet_ms`
- `constraint_ms`
- `maxdiff_ms`
- `collision_ms`
- `classification_ms`
- GPU / SoA 优化开关

这使得 CPU、OpenMP、SoA 和 CUDA 路径可以用同一套接口进行瓶颈分析和性能对比。

## 正确性说明

GPU 路径不应被期待与 CPU baseline 做到逐位一致。主要原因是约束求解的更新顺序发生了变化：

- 原始 CPU 路径接近原地 Gauss-Seidel 更新；
- GPU 路径使用按方向和颜色组划分的约束调度；
- CPU、OpenMP 和 CUDA 之间的浮点运算顺序也不同。

对于科研或工程应用，建议同时比较运行时间和任务级指标，例如 accuracy、F1、IoU，或在有标签数据集上进行地面/非地面点质量评估。

## 原始 CSF 引用

本项目基于 Cloth Simulation Filter 算法：

W. Zhang, J. Qi, P. Wan, H. Wang, D. Xie, X. Wang, and G. Yan,
"An Easy-to-Use Airborne LiDAR Data Filtering Method Based on Cloth Simulation,"
Remote Sensing, 8(6), 501, 2016.

原始 CSF 项目：

https://github.com/jianboqi/CSF

## License

本仓库沿用原始 Apache-2.0 许可证。详见 `LICENSE.txt`。
