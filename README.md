# High-Performance Cloth-Simulation Ground Filtering

Languages: **English** | [简体中文](README.zh-CN.md)

This repository is an optimized implementation of the Cloth Simulation Filter
(CSF) for large-scale airborne LiDAR / point-cloud ground filtering.

On a 10-file LAS benchmark with **548.8M points** in total, the optimized GPU
pipeline reduced end-to-end runtime from **7061.194 s** to **285.578 s**,
including LAS output time:

| Variant | End-to-end time | Speedup vs original | Speedup vs OpenMP |
|---|---:|---:|---:|
| Original CSF, OpenMP disabled | 7061.194 s | 1.00x | - |
| Original CSF + OpenMP | 2517.762 s | 2.80x | 1.00x |
| Optimized GPU pipeline | 285.578 s | **24.73x** | **8.82x** |

Benchmark setting: same 10 LAS files, `cloth_resolution=0.1`,
`bSloopSmooth=false`, `time_step=0.5`, `class_threshold=0.05`,
`rigidness=1`, `iterations=500`, and end-to-end timing including LAS write.
The exact speedup depends on GPU, CPU, storage, point-cloud shape, and CSF
parameters.

## What Was Optimized

The original algorithm spends most of its time in the iterative cloth
simulation loop, especially constraint solving. This implementation targets
that bottleneck with three main changes:

1. **AoS to SoA data layout**
   - Original particles are stored as `Particle` objects.
   - The optimized path stores hot fields in contiguous arrays such as
     `pos_y[]`, `old_y[]`, `movable[]`, and height buffers.
   - This layout is more cache-friendly and easier to map to CUDA kernels.

2. **Pointer neighbor lists to CSR-style adjacency**
   - Original particles store neighbor relationships through pointer-based
     lists.
   - The optimized path stores adjacency as compact index arrays.
   - This avoids pointer chasing and gives GPU kernels regular indexed access.

3. **CPU simulation to GPU kernels**
   - Verlet integration, colored constraint solving, collision handling,
     MaxDiff reduction, and point classification can be executed on CUDA.
   - Constraint solving uses colored scheduling so that constraints launched in
     the same kernel do not write the same particle endpoint.

The implementation keeps the legacy CPU path available. GPU acceleration is
opt-in and requires a CUDA build.

## Repository Layout

```text
.
|-- CMakeLists.txt
|-- LICENSE.txt
|-- MANIFEST.in
|-- pyproject.toml
|-- setup.py
|-- src/              C++ core, SoA backend, CUDA backend
|-- python/CSF/       Python/SWIG wrapper
`-- CSFDemo/          C++ demo input and executable target
```

## Requirements

Base requirements:

- Python 3.9+
- C++11 compiler
- `numpy`
- `laspy`
- CUDA Toolkit with `nvcc`
- NVIDIA GPU for CUDA execution

## Install: CPU Build

Create an environment first if desired:

```bash
conda create -n csf-hpc python=3.11 -y
conda activate csf-hpc
```

Install dependencies and the package:

```bash
python -m pip install -U pip setuptools wheel numpy laspy
python -m pip install -e . --no-build-isolation
```

By default, OpenMP is enabled when the compiler supports it.

To build without OpenMP:

```bash
CSF_DISABLE_OPENMP=1 python -m pip install -e . --no-build-isolation --force-reinstall
```

Windows PowerShell:

```powershell
$env:CSF_DISABLE_OPENMP = "1"
python -m pip install -e . --no-build-isolation --force-reinstall
```

## Install: CUDA Build

Install CUDA Toolkit first and ensure `nvcc` is visible:

```bash
nvcc --version
```

Then build with CUDA enabled:

```bash
CSF_ENABLE_CUDA=1 CSF_CUDA_ARCH=sm_89 python -m pip install -e . --no-build-isolation --force-reinstall
```

`CSF_CUDA_ARCH` should match your GPU. Examples include `sm_75`, `sm_86`,
and `sm_89`. If unsure, omit it first and let `nvcc` use its default behavior.

## Python Usage

Minimal LAS example:

```python
import json
import numpy as np
import laspy
import CSF

las = laspy.read("input.las")
xyz = np.vstack((las.x, las.y, las.z)).T.astype(np.float64)

csf = CSF.CSF()

# Standard CSF parameters.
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

Enable the optimized GPU path after a CUDA build:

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

Important notes:

- The SoA/GPU path is designed for `bSloopSmooth=false`.
- GPU rasterization is not enabled in this version.
- If `gpu_enabled=true` is requested without a CUDA build, the library raises an
  error instead of silently falling back.

## Writing LAS Output

The library returns ground and non-ground point indices. LAS writing can be done
with `laspy`:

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

## C++ Build

CPU build:

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

Build the demo:

```bash
cmake -S . -B build -DBUILD_DEMO=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
```

CUDA build:

```bash
cmake -S . -B build-cuda -DCSF_ENABLE_CUDA=ON -DCSF_ENABLE_OPENMP=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build-cuda --config Release
```

## Profiling

After `do_filtering`, profiling data can be read from:

```python
profile = json.loads(csf.getLastProfileJson())
```

The profile includes fields such as:

- `backend`
- `cloth_width`, `cloth_height`, `particle_count`
- `bounding_box_ms`
- `cloth_init_ms`
- `rasterization_ms`
- `simulation_ms`
- `verlet_ms`
- `constraint_ms`
- `maxdiff_ms`
- `collision_ms`
- `classification_ms`
- GPU / SoA optimization flags

This makes it possible to reproduce bottleneck analysis and compare CPU,
OpenMP, SoA, and CUDA paths with the same timing interface.

## Correctness Note

The GPU path is not expected to be bit-equivalent to the CPU baseline. The main
reason is that the constraint solver changes update order:

- the original CPU path is close to in-place Gauss-Seidel updates;
- the GPU path uses direction-wise and color-wise constraint scheduling;
- floating-point operation order also changes across CPU, OpenMP, and CUDA.

For scientific use, compare both runtime and task-level metrics such as
accuracy, F1, IoU, or visual ground/non-ground quality on labeled datasets.

## Original CSF Citation

This project is based on the Cloth Simulation Filter algorithm:

W. Zhang, J. Qi, P. Wan, H. Wang, D. Xie, X. Wang, and G. Yan,
"An Easy-to-Use Airborne LiDAR Data Filtering Method Based on Cloth Simulation,"
Remote Sensing, 8(6), 501, 2016.

Original CSF project:

https://github.com/jianboqi/CSF

## License

This repository follows the original Apache-2.0 license. See `LICENSE.txt`.
