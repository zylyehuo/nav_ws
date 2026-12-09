
#include "lio/super_lio_reloc.h"

#include <random>      // std::mt19937 / 采样
#include <numeric>     // std::iota
#include <algorithm>   // std::clamp / std::max
#include <cstring>     // std::memcpy
#include <cstdint>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <chrono>
#include <limits>

#include <fcntl.h>     // ::open / O_RDONLY
#include <unistd.h>    // ::close
#include <sys/mman.h>  // ::mmap / ::munmap / ::madvise
#include <sys/stat.h>  // ::fstat / struct stat
#include <sys/resource.h>

#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>

#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>


using namespace BASIC;

// ================================================================
// 快速 PCD 加载器（mmap + 手动 Header 解析）
// 不依赖 pcl::io，边读边随机降采样（蓄水池采样）
// ================================================================
namespace {

struct FastPCDHeader {
    int     width       = 0;
    int     height      = 0;
    int     point_step  = 0;   // bytes per point
    size_t  num_points  = 0;
    size_t  data_offset = 0;   // bytes to skip (header size)
    bool    is_binary   = false;
    bool    is_binary_compressed = false;
    int     x_off = -1, y_off = -1, z_off = -1;   // byte offsets in one point
    int     x_size = 4, y_size = 4, z_size = 4;   // field byte size
    bool    x_float = true, y_float = true, z_float = true;
};

bool ParseFastPCDHeader(std::ifstream& ifs, FastPCDHeader& hdr)
{
    std::string line;
    std::vector<std::string> fields;
    std::vector<int>         sizes;
    std::vector<char>        types;
    std::vector<int>         counts;

    while (std::getline(ifs, line))
    {
        // 记录 data 行前的偏移（header 末尾）
        if (line.empty() || line[0] == '#') {
            hdr.data_offset = ifs.tellg();
            continue;
        }

        std::istringstream ss(line);
        std::string key;
        ss >> key;

        if (key == "FIELDS") {
            std::string f;
            while (ss >> f) fields.push_back(f);
        }
        else if (key == "SIZE") {
            int v; while (ss >> v) sizes.push_back(v);
        }
        else if (key == "TYPE") {
            char c; while (ss >> c) types.push_back(c);
        }
        else if (key == "COUNT") {
            int v; while (ss >> v) counts.push_back(v);
        }
        else if (key == "WIDTH") {
            ss >> hdr.width;
        }
        else if (key == "HEIGHT") {
            ss >> hdr.height;
        }
        else if (key == "POINTS") {
            ss >> hdr.num_points;
        }
        else if (key == "DATA") {
            std::string dtype;
            ss >> dtype;
            if (dtype == "binary")              hdr.is_binary = true;
            else if (dtype == "binary_compressed") hdr.is_binary_compressed = true;
            // ascii → both false

            // DATA 行结束即 header 结束
            hdr.data_offset = static_cast<size_t>(ifs.tellg());
            break;
        }
        hdr.data_offset = static_cast<size_t>(ifs.tellg());
    }

    if (fields.empty() || sizes.empty() || types.empty()) return false;

    // 计算每个 field 的字节偏移
    int offset = 0;
    for (size_t i = 0; i < fields.size(); ++i)
    {
        int cnt  = (i < counts.size()) ? counts[i] : 1;
        int sz   = (i < sizes.size())  ? sizes[i]  : 4;
        char tp  = (i < types.size())  ? types[i]  : 'F';

        if (fields[i] == "x") { hdr.x_off = offset; hdr.x_size = sz; hdr.x_float = (tp == 'F' || tp == 'f'); }
        if (fields[i] == "y") { hdr.y_off = offset; hdr.y_size = sz; hdr.y_float = (tp == 'F' || tp == 'f'); }
        if (fields[i] == "z") { hdr.z_off = offset; hdr.z_size = sz; hdr.z_float = (tp == 'F' || tp == 'f'); }

        offset += sz * cnt;
    }
    hdr.point_step = offset;

    if (hdr.num_points == 0) hdr.num_points = (size_t)hdr.width * hdr.height;

    return (hdr.x_off >= 0 && hdr.y_off >= 0 && hdr.z_off >= 0);
}

// 从一个点的字节块中读取 float xyz
inline void ReadXYZ(const uint8_t* ptr, const FastPCDHeader& hdr,
                    float& x, float& y, float& z)
{
    // 只处理最常见的 float32 情况（PCD 几乎都是这样）
    std::memcpy(&x, ptr + hdr.x_off, sizeof(float));
    std::memcpy(&y, ptr + hdr.y_off, sizeof(float));
    std::memcpy(&z, ptr + hdr.z_off, sizeof(float));
}

// ----------------------------------------------------------------
// 核心：mmap 快速加载 + 边读边 Reservoir 采样
// keep_ratio: 0.001 = 0.1%
// ----------------------------------------------------------------
bool LoadPCDFast(const std::string& path,
                 PointCloudType&    out_cloud,
                 float              keep_ratio = 0.001f,
                 uint32_t           seed = 42)
{
    out_cloud.clear();

    std::ifstream ifs(path, std::ios::binary);
    if (!ifs.is_open()) {
        LOG(ERROR) << RED << " ---> [FastPCD] Cannot open: " << path << RESET;
        return false;
    }

    FastPCDHeader hdr;
    if (!ParseFastPCDHeader(ifs, hdr)) {
        LOG(ERROR) << RED << " ---> [FastPCD] Header parse failed: " << path << RESET;
        return false;
    }

    if (hdr.is_binary_compressed) {
        LOG(ERROR) << RED << " ---> [FastPCD] binary_compressed not supported, fallback to PCL." << RESET;
        return false;   // 调用者走 PCL fallback
    }

    const size_t N      = hdr.num_points;
    const size_t target = std::max<size_t>(1, static_cast<size_t>(N * keep_ratio));

    LOG(INFO) << YELLOW
              << " ---> [FastPCD] Total=" << N
              << "  keep=" << keep_ratio * 100.f << "%"
              << "  target=" << target << RESET;

    std::mt19937 rng(seed);
    out_cloud.reserve(target + 64);

    if (hdr.is_binary)
    {
        // ---- mmap 路径（最快）----
        int fd = ::open(path.c_str(), O_RDONLY);
        if (fd < 0) {
            LOG(ERROR) << RED << " ---> [FastPCD] open() failed." << RESET;
            return false;
        }

        struct stat st{};
        ::fstat(fd, &st);
        size_t file_size = static_cast<size_t>(st.st_size);

        void* mapped = ::mmap(nullptr, file_size, PROT_READ, MAP_PRIVATE, fd, 0);
        ::close(fd);

        if (mapped == MAP_FAILED) {
            LOG(ERROR) << RED << " ---> [FastPCD] mmap failed." << RESET;
            return false;
        }

        // 建议内核预读
        ::madvise(mapped, file_size, MADV_SEQUENTIAL);

        const uint8_t* base = reinterpret_cast<const uint8_t*>(mapped)
                              + hdr.data_offset;

        // 部分 Fisher-Yates：只做 target 步，O(target) 而非 O(N)
        // 用 Reservoir Sampling (Algorithm R)，适合流式/顺序访问
        // 先把前 target 个存入 reservoir
        std::vector<size_t> reservoir(target);
        std::iota(reservoir.begin(), reservoir.end(), 0);

        for (size_t i = target; i < N; ++i) {
            std::uniform_int_distribution<size_t> dist(0, i);
            size_t j = dist(rng);
            if (j < target) reservoir[j] = i;
        }

        // 按索引取点（已完成采样）
        for (size_t idx : reservoir) {
            const uint8_t* ptr = base + idx * hdr.point_step;
            float x, y, z;
            ReadXYZ(ptr, hdr, x, y, z);

            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

            PointType pt;
            pt.x = x; pt.y = y; pt.z = z;
            out_cloud.push_back(pt);
        }

        ::munmap(mapped, file_size);
    }
    else
    {
        // ---- ASCII 路径（较慢，但同样边读边采样）----
        // 用 Reservoir Sampling，先全量 pass 一遍
        std::string line;
        ifs.seekg(static_cast<std::streamoff>(hdr.data_offset));

        std::vector<PointType> reservoir_pts(target);
        size_t i = 0;

        while (std::getline(ifs, line)) {
            if (line.empty()) continue;
            std::istringstream ss(line);
            float x, y, z;
            if (!(ss >> x >> y >> z)) continue;
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) { ++i; continue; }

            PointType pt; pt.x = x; pt.y = y; pt.z = z;

            if (i < target) {
                reservoir_pts[i] = pt;
            } else {
                std::uniform_int_distribution<size_t> dist(0, i);
                size_t j = dist(rng);
                if (j < target) reservoir_pts[j] = pt;
            }
            ++i;
        }

        size_t actual = std::min(target, i);
        out_cloud.insert(out_cloud.end(),
                         reservoir_pts.begin(),
                         reservoir_pts.begin() + actual);
    }

    out_cloud.width  = out_cloud.points.size();
    out_cloud.height = 1;
    out_cloud.is_dense = true;

    LOG(INFO) << GREEN
              << " ---> [FastPCD] Loaded " << out_cloud.size() << " points (sampled)."
              << RESET;
    return true;
}

} // anonymous namespace
// ================================================================

namespace LI2Sup{

inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  if (N < 4 || N > 5) return false;
  Eigen::Vector3d center = Eigen::Vector3d::Zero();
  for (int i=0;i<N;++i) {
    if (!points[i].allFinite()) return false;
    center += points[i].cast<double>();
  }
  center /= N;
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (int i=0;i<N;++i) {
    const Eigen::Vector3d delta = points[i].cast<double>()-center;
    covariance.noalias() += delta*delta.transpose();
  }
  // Orthogonal plane fitting must be invariant to translating the map origin.
  // Solving n.p=-1 fixes the intercept before normalizing and biases noisy fits.
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info()!=Eigen::Success || !solver.eigenvalues().allFinite() ||
      solver.eigenvalues()(1)<=1e-12*std::max(1.0,solver.eigenvalues()(2))) return false;
  Eigen::Vector3d normal=solver.eigenvectors().col(0);
  double d=-normal.dot(center);
  if (d<0) { normal=-normal; d=-d; }
  for (int i=0;i<N;++i)
    if (std::abs(normal.dot(points[i].cast<double>())+d)>0.1) return false;
  abcd={normal.x(),normal.y(),normal.z(),d};
  return true;
}

inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}


SuperLIOReLoc::~SuperLIOReLoc(){
  if (reloc_thread_.joinable()) {
    reloc_thread_.join();
  }
}


void SuperLIOReLoc::init(){
  data_wrapper_->set_pose_ready(false);
  const auto init_mode = data_wrapper_->declare_parameter<std::string>(
      "lio.relocation.init_mode", "yaml");
  if (init_mode != "yaml" && init_mode != "rviz") {
    throw std::invalid_argument("lio.relocation.init_mode must be yaml or rviz");
  }
  initial_pose_ready_ = (init_mode == "yaml");
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());
  point_map_.reset(new PointCloudType());
  init_obs_data_.reset(new PointCloudType());
  
  points_world_v3_.reserve(21000);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  LOG(INFO) << GREEN << " ---> [SuperLIO]: initialized." << RESET;

  auto start_time = std::chrono::high_resolution_clock::now();
  SuperLIOReLoc::map_init();
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
  LOG(INFO) << GREEN << " ---> [SuperLIO]: Map init success. Time: " << duration.count() << " ms." << RESET;

  state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
}


bool SuperLIOReLoc::map_init(){
  static bool pcd_loaded = false;
  if(pcd_loaded) return true;

  std::string map_name = g_save_map_dir + "/" + g_map_name;

  // ================================================================
  // 快速加载（mmap / ASCII 自动适配），保留比例由 yaml 参数控制：
  //   lio.relocation.keep_ratio  (0,1]，1.0 = 全图
  //
  // ⚠ 重要：point_map_ 同时被用作全局重定位 NDT/ICP 的“目标点云”。
  //   NDT 会以 setResolution() 的体素尺寸把目标体素化，每个体素需 >= 6 个点
  //   才能拟合高斯，否则该体素被丢弃。若降采样过度（如随机保留 1%），目标点
  //   过稀 → 协方差体素网格几乎为空 → ndt.align() 内部访问空 Kd-tree → 段错误。
  //   故默认 1.0（全图）。仅在地图极大时才考虑下调，并保证每个 1m 体素仍有
  //   足够点（更推荐用体素栅格降采样而非随机降采样）。
  // 
  // 钳制到 (0,1]：若 >1 会让 LoadPCDFast 的采样索引越界。
  // 
  // ================================================================
  // 
  const float kKeepRatio = std::clamp(g_reloc_keep_ratio, 1e-4f, 1.0f);
  if (kKeepRatio != g_reloc_keep_ratio) {
    LOG(WARNING) << YELLOW << " ---> [map_init] keep_ratio "
                 << g_reloc_keep_ratio << " out of range, clamped to "
                 << kKeepRatio << RESET;
  }

  bool fast_ok = LoadPCDFast(map_name, *point_map_, kKeepRatio, /*seed=*/42);

  if (!fast_ok) {
    // fallback：binary_compressed 或其他异常，走 PCL
    LOG(WARNING) << YELLOW << " ---> [map_init] FastPCD fallback to PCL IO." << RESET;
    if (pcl::io::loadPCDFile<PointType>(map_name, *point_map_) == -1) {
      LOG(ERROR) << RED << " ---> Load map failed. File: " << map_name << RESET;
      return false;
    }
    // fallback 时再做降采样
    const size_t N      = point_map_->size();
    const size_t target = std::max<size_t>(1, static_cast<size_t>(N * kKeepRatio));
    std::vector<size_t> indices(N);
    std::iota(indices.begin(), indices.end(), 0);
    std::mt19937 rng(42);
    for (size_t i = 0; i < target; ++i) {
      std::uniform_int_distribution<size_t> dist(i, N - 1);
      std::swap(indices[i], indices[dist(rng)]);
    }
    PointCloudType::Ptr sampled(new PointCloudType());
    sampled->reserve(target);
    for (size_t i = 0; i < target; ++i)
      sampled->push_back((*point_map_)[indices[i]]);
    point_map_ = sampled;
  }
  // ================================================================

  VV3 point_map_v3;
  point_map_v3.reserve(point_map_->size());
  for(const auto& point: *point_map_){
    point_map_v3.emplace_back(point.x, point.y, point.z);
  }

  ivox_->insert(point_map_v3);

  LOG(INFO) << GREEN << " ---> Load map success. File: " << map_name << RESET;
  LOG(INFO) << GREEN << " ---> Map size (after sampling): " << point_map_->size() << RESET;
  ivox_->printInfo();

  pcd_loaded = true;

  data_wrapper_->set_global_map(point_map_);
  // /initialpose 由 relocation_node.cpp 中的常驻订阅统一处理；这里不再创建临时订阅，
  // 避免多线程 executor 下两个回调同时写 flg_get_init_guess_。
  return true;
}



void SuperLIOReLoc::ResetInitAccumulator()
{
  imu_count_ = 0;
  init_frame_count_ = 0;
  mean_gyro_ = V3::Zero();
  mean_acce_ = V3::Zero();
  if (!init_obs_data_) {
    init_obs_data_.reset(new PointCloudType());
  }
  init_obs_data_->clear();
}


CloudPtr SuperLIOReLoc::DownsampleCloud(const CloudPtr& input, double leaf) const
{
  CloudPtr output(new PointCloudType());
  if (!input || input->empty()) return output;

  if (leaf <= 1e-5 || input->size() < 10) {
    *output = *input;
    return output;
  }

  pcl::VoxelGrid<PointType> voxel;
  voxel.setLeafSize(static_cast<float>(leaf),
                    static_cast<float>(leaf),
                    static_cast<float>(leaf));
  voxel.setInputCloud(input);
  voxel.filter(*output);
  return output;
}


CloudPtr SuperLIOReLoc::BuildLocalTarget(const V3& center) const
{
  CloudPtr target(new PointCloudType());
  if (!point_map_ || point_map_->empty()) return target;

  const double radius = std::max(0.1, g_reloc_local_radius);
  const double z_radius = std::max(0.1, g_reloc_local_z_radius);
  const double radius2 = radius * radius;

  target->reserve(std::min<std::size_t>(point_map_->size(), 100000));
  for (const auto& p : *point_map_) {
    const double dx = static_cast<double>(p.x) - static_cast<double>(center.x());
    const double dy = static_cast<double>(p.y) - static_cast<double>(center.y());
    const double dz = static_cast<double>(p.z) - static_cast<double>(center.z());
    if (std::abs(dz) > z_radius) continue;
    if (dx * dx + dy * dy > radius2) continue;
    target->push_back(p);
  }

  const int max_target = std::max(0, g_reloc_max_target_points);
  if (max_target > 0 && target->size() > static_cast<std::size_t>(max_target)) {
    CloudPtr sampled(new PointCloudType());
    sampled->reserve(max_target);

    std::vector<std::size_t> reservoir(max_target);
    std::iota(reservoir.begin(), reservoir.end(), 0);
    std::mt19937 rng(42);
    for (std::size_t i = max_target; i < target->size(); ++i) {
      std::uniform_int_distribution<std::size_t> dist(0, i);
      const std::size_t j = dist(rng);
      if (j < static_cast<std::size_t>(max_target)) reservoir[j] = i;
    }
    for (const auto idx : reservoir) sampled->push_back((*target)[idx]);
    target = sampled;
  }

  target->width = target->size();
  target->height = 1;
  target->is_dense = true;
  return target;
}


void SuperLIOReLoc::PublishDebugCloud(const CloudPtr& src_imu,
                                      const M4& T_world_imu,
                                      double stamp) const
{
  if (!g_reloc_pub_debug_cloud || !src_imu || src_imu->empty()) return;

  CloudPtr debug_world(new PointCloudType());
  pcl::transformPointCloud(*src_imu,
                           *debug_world,
                           T_world_imu.matrix().cast<float>());
  data_wrapper_->pub_cloud_world(debug_world, stamp);
}


bool SuperLIOReLoc::SetFilterInitialState(const M4& init_T,
                                          const V3& mean_gyro,
                                          const V3& mean_acce,
                                          const V3& ref_gravity,
                                          double timestamp)
{
  if (mean_acce.norm() < 1e-6) {
    LOG(WARNING) << YELLOW
                 << " ---> [Reloc] IMU acceleration norm too small, wait more IMU."
                 << RESET;
    return false;
  }

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  const float imu_scale = static_cast<float>(g_gravity_norm / mean_acce.norm());
  kf_->SetInitialConditions(options, mean_gyro, V3::Zero(), imu_scale, ref_gravity);

  auto state = kf_->GetSysState();
  state.R = SO3(init_T.block<3, 3>(0, 0));
  state.p = init_T.block<3, 1>(0, 3);
  state.timestamp = timestamp;
  kf_->SetX(state);

  sys_init_pose_ = kf_->GetSE3();
  return true;
}


void SuperLIOReLoc::StartAsyncLocalRefine(const CloudPtr& src_imu,
                                          const M4& init_T,
                                          uint64_t generation,
                                          double stamp)
{
  if (reloc_thread_.joinable()) {
    if (reloc_thread_running_.load()) {
      LOG(WARNING) << YELLOW
                   << " ---> [Reloc] Previous local refine is still running; wait before starting a new one."
                   << RESET;
      return;
    }
    reloc_thread_.join();
  }

  reloc_thread_running_.store(true);
  reloc_thread_ = std::thread(
      [this, src_imu, init_T, generation, stamp]() {
        RelocResult result = RunLocalRefine(src_imu, init_T, generation, stamp);
        {
          std::lock_guard<std::mutex> lock(reloc_mutex_);
          if (result.generation == reloc_generation_.load()) {
            reloc_result_ = result;
            reloc_result_ready_ = true;
          }
        }
        reloc_thread_running_.store(false);
      });
}


SuperLIOReLoc::RelocResult SuperLIOReLoc::RunLocalRefine(const CloudPtr& src_imu,
                                                          const M4& init_T,
                                                          uint64_t generation,
                                                          double stamp)
{
  RelocResult result;
  result.generation = generation;
  result.stamp = stamp;
  result.T = init_T;
  result.source = src_imu;
  result.fitness = std::numeric_limits<double>::infinity();

  const auto time_begin = std::chrono::steady_clock::now();

  if (!src_imu || src_imu->empty()) {
    result.message = "empty source scan";
    return result;
  }

  if (!g_reloc_local_refine || (!g_reloc_use_ndt && !g_reloc_use_icp)) {
    result.success = true;
    result.fitness = 0.0;
    result.message = "local refine disabled; use RViz/YAML pose directly";
    return result;
  }

  const V3 center = init_T.block<3, 1>(0, 3);
  CloudPtr local_target = BuildLocalTarget(center);
  if (!local_target || local_target->size() < static_cast<std::size_t>(std::max(1, g_reloc_min_target_points))) {
    std::ostringstream oss;
    oss << "local target too small: " << (local_target ? local_target->size() : 0);
    result.message = oss.str();
    return result;
  }

  CloudPtr source_ds = DownsampleCloud(src_imu, g_reloc_source_voxel);
  CloudPtr target_ds = DownsampleCloud(local_target, g_reloc_target_voxel);

  if (!source_ds || source_ds->empty()) {
    result.message = "source scan empty after voxel filter";
    return result;
  }
  if (!target_ds || target_ds->size() < static_cast<std::size_t>(std::max(1, g_reloc_min_target_points))) {
    std::ostringstream oss;
    oss << "local target too small after voxel filter: " << (target_ds ? target_ds->size() : 0);
    result.message = oss.str();
    return result;
  }

  LOG(INFO) << YELLOW
            << " ---> [Reloc] Local refine start. src=" << source_ds->size()
            << " target=" << target_ds->size()
            << " ndt=" << (g_reloc_use_ndt ? "true" : "false")
            << " icp=" << (g_reloc_use_icp ? "true" : "false")
            << " ndt_max_iterations=" << g_reloc_ndt_max_iterations
            << RESET;

  pcl::PointCloud<pcl::PointXYZI>::Ptr aligned(new pcl::PointCloud<pcl::PointXYZI>());
  Eigen::Matrix4f current_T = init_T.matrix().cast<float>();
  bool converged = true;

  if (g_reloc_use_ndt) {
    pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt;
    ndt.setTransformationEpsilon(1e-4);
    ndt.setEuclideanFitnessEpsilon(1e-4);
    ndt.setMaximumIterations(std::max(1, g_reloc_ndt_max_iterations));
    ndt.setResolution(std::max(0.1, g_reloc_ndt_resolution));
    ndt.setInputTarget(target_ds);
    ndt.setInputSource(source_ds);
    ndt.align(*aligned, current_T);

    converged = ndt.hasConverged();
    result.fitness = ndt.getFitnessScore();
    current_T = ndt.getFinalTransformation();

    if (!converged) {
      result.message = "NDT did not converge";
      return result;
    }
  }

  if (g_reloc_use_icp) {
    pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
    const double correspondence_distance = std::max(0.05, g_reloc_max_corr_dist);
    icp.setMaxCorrespondenceDistance(correspondence_distance);
    icp.setMaximumIterations(std::max(1, g_reloc_icp_max_iterations));
    icp.setTransformationEpsilon(1e-4);
    icp.setEuclideanFitnessEpsilon(1e-4);
    icp.setRANSACIterations(0);
    icp.setInputTarget(target_ds);
    icp.setInputSource(source_ds);
    icp.align(*aligned, current_T);

    converged = icp.hasConverged();
    // The target is a local crop. Points without a permitted ICP correspondence
    // must not contribute arbitrarily distant nearest-neighbor errors to its score.
    // PCL compares this argument with squared NN distances (units: m^2).
    result.fitness = icp.getFitnessScore(correspondence_distance * correspondence_distance);
    current_T = icp.getFinalTransformation();

    if (!converged) {
      result.message = "ICP did not converge";
      return result;
    }
  }

  const auto time_end = std::chrono::steady_clock::now();
  result.elapsed_ms = std::chrono::duration<double, std::milli>(time_end - time_begin).count();
  result.T = current_T.cast<scalar>();

  if (g_reloc_max_time_ms > 0.0 && result.elapsed_ms > g_reloc_max_time_ms) {
    result.timeout = true;
    std::ostringstream oss;
    oss << "local refine timeout: " << result.elapsed_ms << " ms > " << g_reloc_max_time_ms << " ms";
    result.message = oss.str();
    return result;
  }

  if (!result.T.allFinite() || !std::isfinite(result.fitness)) {
    result.message = "non-finite registration result";
    return result;
  }

  if (g_reloc_use_icp && result.fitness > g_reloc_fitness_thresh) {
    std::ostringstream oss;
    oss << "fitness too large: " << result.fitness << " > " << g_reloc_fitness_thresh;
    result.message = oss.str();
    return result;
  }

  result.success = true;
  result.message = "local refine success";
  return result;
}


void SuperLIOReLoc::ApplyAsyncRelocResultIfReady()
{
  RelocResult result;
  {
    std::lock_guard<std::mutex> lock(reloc_mutex_);
    if (!reloc_result_ready_) return;
    result = reloc_result_;
    reloc_result_ready_ = false;
  }

  if (result.generation != reloc_generation_.load()) {
    return;
  }

  if (!result.success) {
    data_wrapper_->set_pose_ready(false);
    reloc_state_ = RelocState::FAILED;
    reloc_refine_started_ = false;
    state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
    ResetInitAccumulator();

    LOG(WARNING) << RED
                 << " ---> [Reloc] Local refine failed. " << result.message
                 << " fitness=" << result.fitness
                 << " time=" << result.elapsed_ms << " ms. Waiting for new /initialpose."
                 << RESET;
    return;
  }

  auto state = kf_->GetSysState();
  state.R = SO3(result.T.block<3, 3>(0, 0));
  state.p = result.T.block<3, 1>(0, 3);
  state.timestamp = result.stamp;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();

  reloc_state_ = RelocState::TRACKING;
  data_wrapper_->set_pose_ready(true);
  reloc_refine_started_ = false;
  update_delay_count_ = std::max(0, g_reloc_update_map_delay_frames);
  update_step_count_ = 0;
  output_step_count_ = 0;

  PublishDebugCloud(result.source, result.T, result.stamp);

  LOG(INFO) << GREEN
            << " ---> [Reloc] Local refine success. fitness=" << result.fitness
            << " time=" << result.elapsed_ms << " ms. Enter TRACKING.\n"
            << result.T
            << RESET;
}


bool SuperLIOReLoc::kf_init(){
  {
    std::lock_guard<std::mutex> lock(reloc_mutex_);
    if (!initial_pose_ready_) return false;
  }
  ApplyAsyncRelocResultIfReady();

  bool has_new_init_guess = false;
  bool failed_waiting_for_pose = false;
  {
    std::lock_guard<std::mutex> lock(reloc_mutex_);
    failed_waiting_for_pose = (reloc_state_ == RelocState::FAILED && !flg_get_init_guess_);
    if(flg_get_init_guess_){
      flg_get_init_guess_ = false;
      reloc_state_ = RelocState::WAIT_INIT;
      reloc_refine_started_ = false;
      has_new_init_guess = true;
    }
  }
  if (failed_waiting_for_pose) {
    return false;
  }

  /// get init guess from ROS topic.
  if(has_new_init_guess){
    ResetInitAccumulator();
    return false;
  }

  if (g_reloc_local_refine && reloc_thread_running_.load()) {
    return false;
  }

  if (!init_obs_data_) init_obs_data_.reset(new PointCloudType());

  CloudPtr point_cloud_pcl(new PointCloudType());
  point_cloud_pcl->reserve(measures_.lidar.pc->size());
  for(std::size_t i = 0; i < measures_.lidar.pc->size(); i++){
    auto p = measures_.lidar.pc->points[i];
    PointType point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    point_cloud_pcl->points.push_back(point);
  }

  if(init_frame_count_ < g_reloc_init_frames){
    *init_obs_data_ += *point_cloud_pcl;
  }
  init_frame_count_++;

  for(auto& imu: measures_.imu){
    imu_count_ ++;
    mean_gyro_ += (imu.gyr - mean_gyro_) / imu_count_;
    mean_acce_ += (imu.acc - mean_acce_) / imu_count_;
  }

  if(imu_count_ < g_reloc_imu_init_samples){
    return false;
  }

  if(init_frame_count_ < g_reloc_init_frames){
    return false;
  }

  LOG(INFO) << YELLOW
            << " ---> [Reloc] INIT start. obs=" << init_obs_data_->size()
            << " global_map=" << (point_map_ ? point_map_->size() : 0)
            << " init_frames=" << g_reloc_init_frames
            << " imu_samples=" << imu_count_
            << RESET;

  V3 gravity = - mean_acce_ * g_gravity_norm / mean_acce_.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix();
  M3 rot = R_yaw_inv * init_rot;

  SE3 init_pose_copy;
  {
    std::lock_guard<std::mutex> lock(reloc_mutex_);
    init_pose_copy = re_init_pose_;
  }

  M3 init_guess_R = init_pose_copy.R_ * rot;
  V3 init_guess_t = init_pose_copy.t_;
  M4 init_guess_T = M4::Identity();
  init_guess_T.block<3, 3>(0, 0) = init_guess_R;
  init_guess_T.block<3, 1>(0, 3) = init_guess_t;

  CloudPtr src_imu(new PointCloudType());
  pcl::transformPointCloud(*init_obs_data_, *src_imu, g_lidar_imu.matrix().cast<float>());

  const double stamp = measures_.lidar.end_time;
  if (!SetFilterInitialState(init_guess_T, mean_gyro_, mean_acce_, ref_gravity, stamp)) {
    return false;
  }

  // 先把 RViz/YAML 给定初值的候选 scan 发出去，RViz 会立即有反馈。
  PublishDebugCloud(src_imu, init_guess_T, stamp);

  update_delay_count_ = std::max(0, g_reloc_update_map_delay_frames);
  update_step_count_ = 0;
  output_step_count_ = 0;

  const uint64_t generation = reloc_generation_.load();
  if (g_reloc_local_refine && (g_reloc_use_ndt || g_reloc_use_icp)) {
    reloc_state_ = RelocState::REFINING;
    reloc_refine_started_ = true;
    StartAsyncLocalRefine(src_imu, init_guess_T, generation, stamp);
    init_obs_data_->clear();
    LOG(INFO) << YELLOW
              << " ---> [Reloc] Enter TENTATIVE tracking and run local refine asynchronously."
              << RESET;
    return true;
  }

  reloc_state_ = RelocState::TRACKING;
  data_wrapper_->set_pose_ready(true);
  reloc_refine_started_ = false;
  init_obs_data_->clear();

  LOG(INFO) << GREEN
            << " ---> [Reloc] Local refine disabled, enter TRACKING with init pose directly."
            << RESET;
  return true;
}



void SuperLIOReLoc::UpdateMap() {
  ApplyAsyncRelocResultIfReady();

  if(!g_update_map) return;
  if(reloc_state_ != RelocState::TRACKING) return;

  if(update_delay_count_ > 0){
    update_delay_count_--;
    if (update_delay_count_ % 10 == 0 || update_delay_count_ == 0) {
      std::cout << "\rUpdate map Delay frames left: "
                << update_delay_count_ << std::flush;
    }
    return;
  }

  update_step_count_++;
  const int update_step = std::max(1, g_reloc_update_map_step);
  if(update_step_count_ % update_step != 0) return;

  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  ivox_->insert(points_world_v3_);
}


void SuperLIOReLoc::Output() {
  ApplyAsyncRelocResultIfReady();

  // Candidate/rejected poses must never activate downstream navigation.
  if (reloc_state_ != RelocState::TRACKING) return;
  auto state = kf_->GetNavState();
  data_wrapper_->pub_odom(state);

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    output_step_count_++;
    const int pub_step = std::max(1, g_pub_step);
    if(output_step_count_ % pub_step != 0){
      return;
    }
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }
}



void SuperLIOReLoc::SetInitPose(const M3& R, const V3& t)
{
  data_wrapper_->set_pose_ready(false);
  {
    std::lock_guard<std::mutex> lock(reloc_mutex_);
    // 直接用 SE3 构造函数整体赋值，与构造函数里的写法完全一致
    re_init_pose_ = SE3(SO3(R), t);

    initial_pose_ready_ = true;

    flg_get_init_guess_ = true;
    reloc_state_ = RelocState::WAIT_INIT;
    reloc_refine_started_ = false;
    reloc_result_ready_ = false;
    reloc_generation_.fetch_add(1);
  }

  ResetInitAccumulator();
  update_delay_count_ = std::max(0, g_reloc_update_map_delay_frames);
  update_step_count_ = 0;
  output_step_count_ = 0;
  state_fn_ = &SuperLIOReLoc::stateWaitKFInit;

  // 清空旧传感器缓存，避免 RViz 新初值后又消费旧 LiDAR/IMU backlog。
  if (data_wrapper_) {
    data_wrapper_->clear();
  }

  LOG(INFO) << GREEN
            << " ---> [SuperLIO ReLoc]: Received init pose from RViz. Reset relocation.\n"
            << "      t = [" << t.transpose() << "]\n"
            << "      R =\n" << R
            << RESET;
}


} // namespace END.
