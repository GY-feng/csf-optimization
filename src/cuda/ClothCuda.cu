#include "ClothCuda.cuh"
#include "CudaUtils.cuh"
#include "../Particle.h"
#include <chrono>
#include <cmath>
#include <stdexcept>

// CUDA backend for the optimized CSF cloth simulation.
//
// High-level division of labor:
//   1. CPU side still handles LAS I/O, point-cloud loading, bounding box,
//      terrain rasterization, and final LAS/report output.
//   2. GPU side handles the iterative cloth simulation:
//      Verlet integration -> colored constraint solving -> maxDiff check ->
//      terrain collision.
//   3. If GPU classification is enabled, GPU also computes one ground/non-ground
//      flag per input point. The final index vectors are still compacted on CPU.
//
// Data layout:
//   This file works with ClothSoA arrays instead of Particle objects. The hot
//   values are copied to device arrays such as pos_y[], old_y[], movable[],
//   heightvals[]. X/Z positions are fixed by the cloth grid and are not updated
//   during simulation, so the kernels only update the vertical coordinate pos_y.
namespace {

using Clock = std::chrono::steady_clock;

double elapsedMs(const Clock::time_point& start, const Clock::time_point& end)
{
    return std::chrono::duration<double, std::milli>(end - start).count();
}

// These two lookup tables reproduce the displacement scale used by the original
// CPU Particle::satisfyConstraintSelf() logic for different rigidness values.
// The name is inherited from the original implementation:
//   - singleMove: only one endpoint of a constraint can move.
//   - doubleMove: both endpoints can move, so each endpoint takes part of the
//     correction.
// They are placed in CUDA constant memory because every constraint thread reads
// the same small table repeatedly.
__constant__ double kSingleMove[15] = {
    0, 0.3, 0.51, 0.657, 0.7599,
    0.83193, 0.88235, 0.91765, 0.94235, 0.95965,
    0.97175, 0.98023, 0.98616, 0.99031, 0.99322
};

__constant__ double kDoubleMove[15] = {
    0, 0.3, 0.42, 0.468, 0.4872,
    0.4949, 0.498, 0.4992, 0.4997, 0.4999,
    0.4999, 0.5, 0.5, 0.5, 0.5
};

int gridSize(int count, int blockSize)
{
    // Number of CUDA blocks needed for "one thread per item" kernels.
    // At least one block is returned so empty/degenerate inputs do not produce
    // an invalid zero-block launch.
    int blocks = (count + blockSize - 1) / blockSize;
    return blocks > 0 ? blocks : 1;
}

// Verlet integration kernel.
//
// Parallel mapping:
//   one CUDA thread -> one cloth particle.
//
// What it does:
//   For movable particles, update vertical position pos_y using current position,
//   previous position old_y, damping, acceleration, and time_step^2.
//
// Why only pos_y:
//   In CSF the cloth grid is fixed in X/Z; only the vertical coordinate moves
//   while the cloth falls onto the inverted terrain.
__global__ void verletKernel(double* pos_y,
                             double* old_y,
                             const double* acceleration_y,
                             const unsigned char* movable,
                             double time_step2,
                             int count)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count || !movable[i]) {
        return;
    }

    double temp = pos_y[i];
    pos_y[i] = pos_y[i] + (pos_y[i] - old_y[i]) * (1.0 - DAMPING) + acceleration_y[i] * time_step2;
    old_y[i] = temp;
}

// Colored constraint-solving kernel.
//
// Parallel mapping:
//   one CUDA thread -> one candidate starting particle p1 for the current
//   constraint direction (dx, dy) and the current color group.
//
// Why coloring is needed:
//   A constraint update writes both endpoints, p1 and p2. If two GPU threads
//   process edges sharing the same endpoint at the same time, they may write the
//   same pos_y element concurrently. That would make the result depend on thread
//   scheduling. Instead of using expensive locks/atomics, this kernel processes
//   one color group at a time. For a fixed direction, particles in the same color
//   group are spaced far enough apart that their constraint edges do not share
//   endpoints.
//
// Coloring rule for a direction:
//   period_x = abs(dx) + 1
//   period_y = abs(dy) + 1
//   color    = (x mod period_x, y mod period_y)
//
// Example:
//   For direction (dx=1, dy=1), period_x=2 and period_y=2, so there are 4 color
//   groups. Each kernel launch handles only one of the 4 groups.
__global__ void constraintColoredKernel(double* pos_y,
                                        const unsigned char* movable,
                                        int width,
                                        int height,
                                        int dx,
                                        int dy,
                                        int period_x,
                                        int period_y,
                                        int color_x,
                                        int color_y,
                                        int constraint_iterations)
{
    int p1 = blockIdx.x * blockDim.x + threadIdx.x;
    int count = width * height;
    if (p1 >= count) {
        return;
    }

    int x1 = p1 % width;
    int y1 = p1 / width;

    // Keep only the starting particles that belong to the color group selected
    // by this kernel launch. Other threads exit immediately.
    if ((x1 % period_x) != color_x || (y1 % period_y) != color_y) {
        return;
    }

    // The current launch handles exactly one constraint direction. The neighbor
    // endpoint p2 is obtained by shifting p1 by (dx, dy) in grid coordinates.
    int x2 = x1 + dx;
    int y2 = y1 + dy;
    if (x2 < 0 || x2 >= width || y2 < 0 || y2 >= height) {
        return;
    }

    int p2 = y2 * width + x2;

    // Rest length in the vertical-only constraint formulation is zero in this
    // inherited CSF logic, so the correction is simply the height difference
    // between the two endpoints.
    double correction = pos_y[p2] - pos_y[p1];
    double doubleMove = constraint_iterations > 14 ? 0.5 : kDoubleMove[constraint_iterations];
    double singleMove = constraint_iterations > 14 ? 1.0 : kSingleMove[constraint_iterations];

    // Match the original movable/immovable endpoint behavior:
    //   - both movable: split the correction between p1 and p2;
    //   - only p1 movable: move p1;
    //   - only p2 movable: move p2;
    //   - both immovable: do nothing.
    if (movable[p1] && movable[p2]) {
        double correctionHalf = correction * doubleMove;
        pos_y[p1] += correctionHalf;
        pos_y[p2] -= correctionHalf;
    } else if (movable[p1] && !movable[p2]) {
        pos_y[p1] += correction * singleMove;
    } else if (!movable[p1] && movable[p2]) {
        pos_y[p2] -= correction * singleMove;
    }
}

// Terrain collision kernel.
//
// Parallel mapping:
//   one CUDA thread -> one cloth particle.
//
// If a particle falls below the rasterized terrain height, snap it back to the
// terrain surface and mark it immovable. This is how the simulated cloth
// gradually settles on the terrain.
__global__ void collisionKernel(double* pos_y,
                                unsigned char* movable,
                                const double* heightvals,
                                int count)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count) {
        return;
    }

    if (pos_y[i] < heightvals[i]) {
        if (movable[i]) {
            pos_y[i] = heightvals[i];
        }
        movable[i] = 0;
    }
}

// Per-particle displacement kernel for convergence checking.
//
// The original CPU code stops early if the maximum vertical displacement in the
// current iteration is small enough. Here each thread computes one particle's
// displacement; reduceMaxDevice() later reduces this array to one maxDiff value.
__global__ void diffKernel(const double* pos_y,
                           const double* old_y,
                           const unsigned char* movable,
                           double* diff,
                           int count)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= count) {
        return;
    }
    diff[i] = movable[i] ? fabs(old_y[i] - pos_y[i]) : 0.0;
}

// Point classification kernel.
//
// Parallel mapping:
//   one CUDA thread -> one input point.
//
// For each point:
//   1. Locate the surrounding cloth cell in X/Z.
//   2. Bilinearly interpolate cloth height fxy from the four neighboring cloth
//      particles.
//   3. Compare point height pc_y against fxy. If the distance is smaller than
//      class_threshold, mark the point as ground.
//
// The kernel writes only a compact byte flag per point. Building the final
// ground/off-ground index vectors is still done on CPU for simplicity.
__global__ void classifyKernel(const double* pc_x,
                               const double* pc_y,
                               const double* pc_z,
                               int point_count,
                               const double* pos_y,
                               double origin_x,
                               double origin_z,
                               double step_x,
                               double step_y,
                               int width,
                               int height,
                               double class_threshold,
                               unsigned char* ground_flags)
{
    int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= point_count) {
        return;
    }

    double deltaX = pc_x[i] - origin_x;
    double deltaZ = pc_z[i] - origin_z;
    int col0 = static_cast<int>(deltaX / step_x);
    int row0 = static_cast<int>(deltaZ / step_y);
    int col1 = col0 + 1;
    int row1 = row0;
    int col2 = col0 + 1;
    int row2 = row0 + 1;
    int col3 = col0;
    int row3 = row0 + 1;

    if (col0 < 0 || row0 < 0 || col1 >= width || row2 >= height) {
        ground_flags[i] = 0;
        return;
    }

    double subdeltaX = (deltaX - col0 * step_x) / step_x;
    double subdeltaZ = (deltaZ - row0 * step_y) / step_y;

    double fxy = pos_y[row0 * width + col0] * (1 - subdeltaX) * (1 - subdeltaZ) +
                 pos_y[row3 * width + col3] * (1 - subdeltaX) * subdeltaZ +
                 pos_y[row2 * width + col2] * subdeltaX * subdeltaZ +
                 pos_y[row1 * width + col1] * subdeltaX * (1 - subdeltaZ);

    double height_var = fxy - pc_y[i];
    ground_flags[i] = fabs(height_var) < class_threshold ? 1 : 0;
}

template <typename T>
T* copyVectorToDevice(const std::vector<T>& source)
{
    // Allocate device memory and copy one std::vector<T> to GPU. All SoA arrays
    // are transferred this way at the beginning of simulation/classification.
    T* device = 0;
    std::size_t bytes = source.size() * sizeof(T);
    CSF_CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&device), bytes));
    if (bytes > 0) {
        CSF_CUDA_CHECK(cudaMemcpy(device, source.data(), bytes, cudaMemcpyHostToDevice));
    }
    return device;
}

template <typename T>
void copyDeviceToVector(const T* device, std::vector<T>& target)
{
    // Copy device result arrays back to their CPU-side vectors. For simulation
    // we need pos_y/old_y/movable back because later CPU stages may read them.
    std::size_t bytes = target.size() * sizeof(T);
    if (bytes > 0) {
        CSF_CUDA_CHECK(cudaMemcpy(target.data(), device, bytes, cudaMemcpyDeviceToHost));
    }
}

void freeIfAllocated(void* ptr)
{
    if (ptr) {
        cudaFree(ptr);
    }
}

int periodForOffset(int offset)
{
    // Minimum spacing needed so two constraints of this direction and same color
    // do not share endpoints along one axis.
    //
    // Examples:
    //   dx = 1  -> period 2, colors alternate every 2 grid columns.
    //   dx = 2  -> period 3, colors repeat every 3 grid columns.
    //   dx = 0  -> period 1, no separation needed along X.
    int absOffset = offset < 0 ? -offset : offset;
    return absOffset + 1;
}

// Launch all color groups for one constraint direction.
//
// One direction means a fixed neighbor offset, such as:
//   (1, 0)  : right neighbor
//   (0, 1)  : upper neighbor
//   (1, 1)  : upper-right diagonal neighbor
//   (2, 0)  : two-grid horizontal neighbor
//
// For that direction, periodX * periodY kernel launches are used. Each launch
// processes one independent color group.
void launchConstraintFamily(double* pos_y,
                            const unsigned char* movable,
                            int width,
                            int height,
                            int dx,
                            int dy,
                            int blocks,
                            int threads,
                            int constraint_iterations)
{
    int periodX = periodForOffset(dx);
    int periodY = periodForOffset(dy);
    for (int colorY = 0; colorY < periodY; colorY++) {
        for (int colorX = 0; colorX < periodX; colorX++) {
            constraintColoredKernel<<<blocks, threads>>>(
                pos_y,
                movable,
                width,
                height,
                dx,
                dy,
                periodX,
                periodY,
                colorX,
                colorY,
                constraint_iterations);
        }
    }
}

// Launch the same directed constraint families used by the CPU cloth model.
//
// The original Particle neighbor list contains 16 directed offsets:
//   4 direct neighbors at distance 1,
//   4 diagonal neighbors at distance 1,
//   4 direct neighbors at distance 2,
//   4 diagonal neighbors at distance 2.
//
// We keep this order so the GPU path follows the same high-level constraint
// sequence as the legacy code, while each family is internally split into color
// groups to avoid parallel write conflicts.
void launchLegacyOrderedConstraintFamilies(double* pos_y,
                                           const unsigned char* movable,
                                           int width,
                                           int height,
                                           int blocks,
                                           int threads,
                                           int constraint_iterations)
{
    launchConstraintFamily(pos_y, movable, width, height, 1, 0, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, -1, 0, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 0, 1, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 0, -1, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 1, 1, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, -1, -1, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, -1, 1, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 1, -1, blocks, threads, constraint_iterations);

    launchConstraintFamily(pos_y, movable, width, height, 2, 0, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, -2, 0, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 0, 2, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 0, -2, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 2, 2, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, -2, -2, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, -2, 2, blocks, threads, constraint_iterations);
    launchConstraintFamily(pos_y, movable, width, height, 2, -2, blocks, threads, constraint_iterations);
}

}

namespace csf_cuda {

// Run the cloth simulation on GPU.
//
// CPU-visible inputs are stored in ClothSoA:
//   cloth.pos_y[]          current particle height
//   cloth.old_y[]          previous particle height for Verlet integration
//   cloth.acceleration_y[] gravity/acceleration term
//   cloth.heightvals[]     rasterized terrain height under each cloth particle
//   cloth.movable[]        whether each particle is still free to move
//
// This function copies those arrays to GPU once, runs the full iterative loop on
// device, then copies the final pos_y/old_y/movable arrays back to CPU.
void runSimulation(ClothSoA& cloth,
                   int iterations,
                   int constraint_iterations,
                   double time_step2,
                   int device_id,
                   ClothStepProfile& step_profile,
                   double& timestep_ms,
                   double& collision_ms,
                   double& simulation_ms,
                   int& iterations_run)
{
    CSF_CUDA_CHECK(cudaSetDevice(device_id));

    int count = cloth.getSize();

    // Kernels in this file use the standard "one thread per particle/point"
    // mapping. 256 threads per block is a conventional default that gives good
    // occupancy on most NVIDIA GPUs without needing device-specific tuning here.
    int threads = 256;
    int blocks = gridSize(count, threads);

    double* d_pos_y = 0;
    double* d_old_y = 0;
    double* d_acceleration_y = 0;
    double* d_heightvals = 0;
    double* d_diff = 0;
    unsigned char* d_movable = 0;

    Clock::time_point simulationStart = Clock::now();

    try {
        // Host -> device transfer. The simulation loop below uses only device
        // pointers, avoiding CPU/GPU transfers inside the 500-iteration hot loop.
        d_pos_y = copyVectorToDevice(cloth.pos_y);
        d_old_y = copyVectorToDevice(cloth.old_y);
        d_acceleration_y = copyVectorToDevice(cloth.acceleration_y);
        d_heightvals = copyVectorToDevice(cloth.heightvals);
        d_movable = copyVectorToDevice(cloth.movable);

        CSF_CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&d_diff), static_cast<std::size_t>(count) * sizeof(double)));

        // Main simulation loop. The order mirrors the profiled CPU hot path:
        //   1. Verlet integration
        //   2. constraint solving
        //   3. maxDiff convergence check
        //   4. terrain collision
        //
        // cudaDeviceSynchronize() is intentionally used after each stage because
        // the profiler records stage-level timings. Without synchronization,
        // kernel launches are asynchronous and the measured times would be wrong.
        for (int i = 0; i < iterations; i++) {
            Clock::time_point stageStart = Clock::now();

            // Step 1: update every movable particle height by Verlet integration.
            verletKernel<<<blocks, threads>>>(d_pos_y, d_old_y, d_acceleration_y, d_movable, time_step2, count);
            CSF_CUDA_CHECK(cudaGetLastError());
            CSF_CUDA_CHECK(cudaDeviceSynchronize());
            step_profile.verlet_ms += elapsedMs(stageStart, Clock::now());

            stageStart = Clock::now();

            // Step 2: solve cloth constraints. This is the dominant hot path.
            // The launcher expands the 16 legacy constraint directions into
            // color-group kernel launches, so each launch can update endpoints
            // safely in parallel without atomics.
            launchLegacyOrderedConstraintFamilies(
                d_pos_y,
                d_movable,
                cloth.num_particles_width,
                cloth.num_particles_height,
                blocks,
                threads,
                constraint_iterations);
            CSF_CUDA_CHECK(cudaGetLastError());
            CSF_CUDA_CHECK(cudaDeviceSynchronize());
            step_profile.constraint_ms += elapsedMs(stageStart, Clock::now());

            stageStart = Clock::now();

            // Step 3: compute maxDiff for early stopping. First compute one
            // displacement per particle, then reduce the array to a single max.
            diffKernel<<<blocks, threads>>>(d_pos_y, d_old_y, d_movable, d_diff, count);
            CSF_CUDA_CHECK(cudaGetLastError());
            double maxDiff = reduceMaxDevice(d_diff, count);
            CSF_CUDA_CHECK(cudaDeviceSynchronize());
            step_profile.maxdiff_ms += elapsedMs(stageStart, Clock::now());

            stageStart = Clock::now();

            // Step 4: collide cloth particles with terrain. Particles that hit
            // the terrain are fixed by setting movable[i] = 0.
            collisionKernel<<<blocks, threads>>>(d_pos_y, d_movable, d_heightvals, count);
            CSF_CUDA_CHECK(cudaGetLastError());
            CSF_CUDA_CHECK(cudaDeviceSynchronize());
            collision_ms += elapsedMs(stageStart, Clock::now());

            iterations_run = i + 1;
            if ((maxDiff != 0) && (maxDiff < 0.005)) {
                break;
            }
        }

        // Aggregate the same profiling fields used by the CPU backend so reports
        // can compare CPU and GPU runs stage by stage.
        timestep_ms = step_profile.verlet_ms + step_profile.constraint_ms + step_profile.maxdiff_ms;
        simulation_ms = elapsedMs(simulationStart, Clock::now());

        // Device -> host transfer. Later stages may classify on CPU or write
        // reports from CPU-side cloth arrays, so keep ClothSoA synchronized.
        copyDeviceToVector(d_pos_y, cloth.pos_y);
        copyDeviceToVector(d_old_y, cloth.old_y);
        copyDeviceToVector(d_movable, cloth.movable);
    } catch (...) {
        freeIfAllocated(d_pos_y);
        freeIfAllocated(d_old_y);
        freeIfAllocated(d_acceleration_y);
        freeIfAllocated(d_heightvals);
        freeIfAllocated(d_diff);
        freeIfAllocated(d_movable);
        throw;
    }

    freeIfAllocated(d_pos_y);
    freeIfAllocated(d_old_y);
    freeIfAllocated(d_acceleration_y);
    freeIfAllocated(d_heightvals);
    freeIfAllocated(d_diff);
    freeIfAllocated(d_movable);
}

// Classify input points on GPU after cloth simulation.
//
// The point cloud container is still AoS-like on CPU, so this function first
// packs it into SoA arrays pc_x/pc_y/pc_z. The GPU kernel computes one byte flag
// per point. The final std::vector<int> index lists are constructed on CPU.
void classify(const ClothSoA& cloth,
              const csf::PointCloud& pc,
              double class_threshold,
              int device_id,
              std::vector<int>& groundIndexes,
              std::vector<int>& offGroundIndexes)
{
    CSF_CUDA_CHECK(cudaSetDevice(device_id));

    int pointCount = static_cast<int>(pc.size());

    // Convert CPU point cloud from object layout to three contiguous coordinate
    // arrays. This makes the GPU kernel read coalesced coordinate streams.
    std::vector<double> pc_x(pointCount);
    std::vector<double> pc_y(pointCount);
    std::vector<double> pc_z(pointCount);
    for (int i = 0; i < pointCount; i++) {
        pc_x[i] = pc[i].x;
        pc_y[i] = pc[i].y;
        pc_z[i] = pc[i].z;
    }

    double* d_pc_x = 0;
    double* d_pc_y = 0;
    double* d_pc_z = 0;
    double* d_pos_y = 0;
    unsigned char* d_ground_flags = 0;

    try {
        // Copy point coordinates and final cloth height field to GPU.
        d_pc_x = copyVectorToDevice(pc_x);
        d_pc_y = copyVectorToDevice(pc_y);
        d_pc_z = copyVectorToDevice(pc_z);
        d_pos_y = copyVectorToDevice(cloth.pos_y);

        // One output byte per point: 1 means ground, 0 means non-ground.
        CSF_CUDA_CHECK(cudaMalloc(reinterpret_cast<void**>(&d_ground_flags), static_cast<std::size_t>(pointCount) * sizeof(unsigned char)));

        int threads = 256;
        int blocks = gridSize(pointCount, threads);

        // GPU classification: each thread computes point-to-cloth distance for
        // one point and writes a ground flag.
        classifyKernel<<<blocks, threads>>>(
            d_pc_x,
            d_pc_y,
            d_pc_z,
            pointCount,
            d_pos_y,
            cloth.origin_pos.f[0],
            cloth.origin_pos.f[2],
            cloth.step_x,
            cloth.step_y,
            cloth.num_particles_width,
            cloth.num_particles_height,
            class_threshold,
            d_ground_flags);
        CSF_CUDA_CHECK(cudaGetLastError());
        CSF_CUDA_CHECK(cudaDeviceSynchronize());

        // Copy flags back and compact them into the Python-visible index lists.
        // This avoids implementing a GPU prefix-sum/compaction path in the first
        // GPU classification version.
        std::vector<unsigned char> groundFlags(pointCount);
        CSF_CUDA_CHECK(cudaMemcpy(groundFlags.data(), d_ground_flags,
                                  static_cast<std::size_t>(pointCount) * sizeof(unsigned char),
                                  cudaMemcpyDeviceToHost));

        groundIndexes.clear();
        offGroundIndexes.clear();
        for (int i = 0; i < pointCount; i++) {
            if (groundFlags[i]) {
                groundIndexes.push_back(i);
            } else {
                offGroundIndexes.push_back(i);
            }
        }
    } catch (...) {
        freeIfAllocated(d_pc_x);
        freeIfAllocated(d_pc_y);
        freeIfAllocated(d_pc_z);
        freeIfAllocated(d_pos_y);
        freeIfAllocated(d_ground_flags);
        throw;
    }

    freeIfAllocated(d_pc_x);
    freeIfAllocated(d_pc_y);
    freeIfAllocated(d_pc_z);
    freeIfAllocated(d_pos_y);
    freeIfAllocated(d_ground_flags);
}

}
