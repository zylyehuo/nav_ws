

#ifndef SUPER_LIO_RELOCATION_H_
#define SUPER_LIO_RELOCATION_H_


#include "super_lio.h"

#include <atomic>
#include <mutex>
#include <string>
#include <thread>


namespace LI2Sup{

class SuperLIOReLoc : public SuperLIO {
public:
  SuperLIOReLoc(){
    BASIC::V3 init_t = BASIC::V3(g_init_px, g_init_py, g_init_pz);
    Eigen::Matrix3d init_R = (Eigen::AngleAxisd(g_init_yaw / 180 * M_PI, Eigen::Vector3d::UnitZ()) *
                              Eigen::AngleAxisd(g_init_pitch /180 * M_PI, Eigen::Vector3d::UnitY()) *
                              Eigen::AngleAxisd(g_init_roll / 180 * M_PI, Eigen::Vector3d::UnitX())).toRotationMatrix();
                
    BASIC::M3 init_R2 = init_R.cast<BASIC::scalar>();             
      
    re_init_pose_ = BASIC::SE3(BASIC::SO3(init_R2), init_t);
  };
  ~SuperLIOReLoc();

  void init() override;

  /// 运行中由 RViz "2D Pose Estimate"(/initialpose) 触发，重新发起重定位。
  /// 会重置 re_init_pose_ / flg_get_init_guess_，并把状态机拉回 stateWaitKFInit。
  void SetInitPose(const BASIC::M3& R, const BASIC::V3& t);

private:
  enum class RelocState {
    WAIT_INIT = 0,
    REFINING,
    TRACKING,
    FAILED
  };

  struct RelocResult {
    uint64_t generation = 0;
    bool success = false;
    bool timeout = false;
    double fitness = 0.0;
    double elapsed_ms = 0.0;
    double stamp = 0.0;
    BASIC::M4 T = BASIC::M4::Identity();
    BASIC::CloudPtr source;
    std::string message;
  };

  bool kf_init() override;
  bool map_init() override;
  void UpdateMap() override;
  void Output() override;

  void ResetInitAccumulator();
  bool SetFilterInitialState(const BASIC::M4& init_T,
                             const BASIC::V3& mean_gyro,
                             const BASIC::V3& mean_acce,
                             const BASIC::V3& ref_gravity,
                             double timestamp);
  void StartAsyncLocalRefine(const BASIC::CloudPtr& src_imu,
                             const BASIC::M4& init_T,
                             uint64_t generation,
                             double stamp);
  RelocResult RunLocalRefine(const BASIC::CloudPtr& src_imu,
                             const BASIC::M4& init_T,
                             uint64_t generation,
                             double stamp);
  void ApplyAsyncRelocResultIfReady();
  BASIC::CloudPtr BuildLocalTarget(const BASIC::V3& center) const;
  BASIC::CloudPtr DownsampleCloud(const BASIC::CloudPtr& input, double leaf) const;
  void PublishDebugCloud(const BASIC::CloudPtr& src_imu,
                         const BASIC::M4& T_world_imu,
                         double stamp) const;

private:
  BASIC::CloudPtr init_obs_data_;
  bool flg_get_init_guess_ = false;
  bool initial_pose_ready_ = true;
  BASIC::SE3 re_init_pose_;

  int imu_count_ = 0;
  int init_frame_count_ = 0;
  BASIC::V3 mean_gyro_ = BASIC::V3::Zero();
  BASIC::V3 mean_acce_ = BASIC::V3::Zero();

  RelocState reloc_state_ = RelocState::WAIT_INIT;
  bool reloc_refine_started_ = false;
  int update_delay_count_ = 0;
  int update_step_count_ = 0;
  int output_step_count_ = 0;

  mutable std::mutex reloc_mutex_;
  std::atomic<uint64_t> reloc_generation_{0};
  std::atomic<bool> reloc_thread_running_{false};
  std::thread reloc_thread_;
  bool reloc_result_ready_ = false;
  RelocResult reloc_result_;
};

} // namespace END.

#endif
