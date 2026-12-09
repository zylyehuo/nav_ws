// Elevator-LIO nav interface and optional prior-map registration.
// The upstream LIO estimator remains the source of relative motion.
#include <condition_variable>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <map>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <thread>

using Cloud = pcl::PointCloud<pcl::PointXYZI>;
using Odom = nav_msgs::msg::Odometry;
using PC = sensor_msgs::msg::PointCloud2;
using Mat = Eigen::Matrix4f;
static Mat matrix(const geometry_msgs::msg::Pose &p) {
  Eigen::Quaternionf q(p.orientation.w, p.orientation.x, p.orientation.y,
                       p.orientation.z);
  if (!q.coeffs().allFinite() || q.norm() < 1e-6)
    throw std::runtime_error("Invalid pose quaternion");
  Mat t = Mat::Identity();
  t.block<3, 3>(0, 0) = q.normalized().toRotationMatrix();
  t(0, 3) = p.position.x;
  t(1, 3) = p.position.y;
  t(2, 3) = p.position.z;
  return t;
}
static geometry_msgs::msg::Pose pose(const Mat &t) {
  geometry_msgs::msg::Pose p;
  Eigen::Quaternionf q(t.block<3, 3>(0, 0));
  q.normalize();
  p.position.x = t(0, 3);
  p.position.y = t(1, 3);
  p.position.z = t(2, 3);
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}
class Localization : public rclcpp::Node {
  bool mapped_, ready_ = false, quit_ = false, have_initial_ = false;
  std::string global_, imu_;
  double voxel_, radius_, corr_, fitness_, interval_, stale_, last_job_ = -1e9,
                                                              last_good_ = -1e9;
  int iterations_, generation_ = 0;
  Mat correction_ = Mat::Identity(), initial_ = Mat::Identity();
  Cloud::Ptr prior_{new Cloud};
  struct Job {
    Cloud::Ptr cloud;
    Mat odom;
    double stamp;
    int generation;
  };
  std::shared_ptr<Job> job_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::thread worker_;
  std::map<int64_t, Odom> odoms_;
  std::map<int64_t, PC> clouds_;
  rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
  rclcpp::Subscription<PC>::SharedPtr cloud_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      init_sub_;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub_, cloud_odom_pub_;
  rclcpp::Publisher<PC>::SharedPtr cloud_pub_, map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  tf2_ros::TransformBroadcaster tf_;
  nav_msgs::msg::Path path_;
  Cloud::Ptr downsample(Cloud::Ptr in) {
    Cloud::Ptr out(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZI> f;
    f.setLeafSize(voxel_, voxel_, voxel_);
    f.setInputCloud(in);
    f.filter(*out);
    return out;
  }
  void registration() {
    while (true) {
      std::shared_ptr<Job> j;
      Mat guess;
      bool initialized;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&] { return quit_ || job_; });
        if (quit_)
          return;
        j = std::move(job_);
        initialized = ready_;
        guess = initialized ? correction_ * j->odom : initial_;
      }
      auto source = downsample(j->cloud);
      Cloud::Ptr target(new Cloud);
      for (const auto &p : *prior_)
        if ((p.getVector3fMap() - guess.block<3, 1>(0, 3)).squaredNorm() <
            radius_ * radius_)
          target->push_back(p);
      bool valid = false;
      double score = 1e9;
      Mat result = guess;
      if (source->size() >= 50 && target->size() >= 100) {
        pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
        icp.setInputSource(source);
        icp.setInputTarget(target);
        icp.setMaximumIterations(iterations_);
        icp.setMaxCorrespondenceDistance(corr_);
        icp.setTransformationEpsilon(1e-6);
        Cloud aligned;
        icp.align(aligned, guess);
        result = icp.getFinalTransformation();
        score = icp.getFitnessScore(corr_);
        // Require actual overlap in addition to a low score on a small subset.
        pcl::search::KdTree<pcl::PointXYZI> tree;
        tree.setInputCloud(target);
        size_t matched = 0;
        for (const auto &p : aligned) {
          std::vector<int> idx(1);
          std::vector<float> d(1);
          if (tree.nearestKSearch(p, 1, idx, d) > 0 && d[0] < corr_ * corr_)
            ++matched;
        }
        valid = icp.hasConverged() && result.allFinite() && score < fitness_ &&
                matched >= source->size() * 0.6;
        if (initialized) {
          Mat delta = guess.inverse() * result;
          valid = valid && delta.block<3, 1>(0, 3).norm() < 0.5 &&
                  Eigen::AngleAxisf(delta.block<3, 3>(0, 0)).angle() < 0.35;
        }
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (j->generation != generation_)
          continue;
        if (valid) {
          correction_ = result * j->odom.inverse();
          ready_ = true;
          last_good_ = j->stamp;
        }
      }
      if (valid && !initialized)
        RCLCPP_INFO(
            get_logger(),
            "Prior-map initialization accepted, mean squared error %.5f m^2",
            score);
      if (!valid)
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Prior-map registration rejected (score %.4f); "
                             "waiting for valid map match/initial pose",
                             score);
    }
  }
  void pair(int64_t key) {
    auto oi = odoms_.find(key);
    auto ci = clouds_.find(key);
    if (oi == odoms_.end() || ci == clouds_.end())
      return;
    Odom out = oi->second;
    PC body = std::move(ci->second);
    odoms_.erase(oi);
    clouds_.erase(ci);
    Mat local = matrix(out.pose.pose), transform = Mat::Identity();
    double stamp = rclcpp::Time(out.header.stamp).seconds();
    Cloud::Ptr scan(new Cloud);
    pcl::fromROSMsg(body, *scan);
    // Upstream publishes the deskewed cloud in its local world frame.
    Cloud imu_cloud;
    pcl::transformPointCloud(*scan, imu_cloud, local.inverse());
    *scan = std::move(imu_cloud);
    if (mapped_) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (have_initial_ && stamp - last_job_ >= interval_) {
        job_ = std::make_shared<Job>(Job{scan, local, stamp, generation_});
        last_job_ = stamp;
        cv_.notify_one();
      }
      if (!ready_ || stamp - last_good_ > stale_)
        return;
      transform = correction_;
    }
    out.header.frame_id = global_;
    out.child_frame_id = imu_;
    out.pose.pose = pose(transform * local);
    // Covariance order is position, rotation; rotate both from local into map
    // axes.
    Eigen::Matrix<double, 6, 6> c, rot = Eigen::Matrix<double, 6, 6>::Zero();
    for (int i = 0; i < 6; ++i)
      for (int k = 0; k < 6; ++k)
        c(i, k) = out.pose.covariance[i * 6 + k];
    rot.block<3, 3>(0, 0) = transform.block<3, 3>(0, 0).cast<double>();
    rot.block<3, 3>(3, 3) = rot.block<3, 3>(0, 0);
    c = rot * c * rot.transpose();
    for (int i = 0; i < 6; ++i)
      for (int k = 0; k < 6; ++k)
        out.pose.covariance[i * 6 + k] = c(i, k);
    odom_pub_->publish(out);
    geometry_msgs::msg::TransformStamped tf;
    tf.header = out.header;
    tf.child_frame_id = imu_;
    tf.transform.rotation = out.pose.pose.orientation;
    tf.transform.translation.x = out.pose.pose.position.x;
    tf.transform.translation.y = out.pose.pose.position.y;
    tf.transform.translation.z = out.pose.pose.position.z;
    tf_.sendTransform(tf);
    cloud_odom_pub_->publish(out);
    if (cloud_pub_->get_subscription_count()) {
      Cloud world;
      pcl::transformPointCloud(*scan, world, transform * local);
      PC msg;
      pcl::toROSMsg(world, msg);
      msg.header = out.header;
      cloud_pub_->publish(msg);
    }
    geometry_msgs::msg::PoseStamped ps;
    ps.header = out.header;
    ps.pose = out.pose.pose;
    path_.header = out.header;
    path_.poses.push_back(ps);
    if (path_.poses.size() > 3000)
      path_.poses.erase(path_.poses.begin());
    if (path_pub_->get_subscription_count())
      path_pub_->publish(path_);
  }

public:
  Localization() : Node("elevator_lio_localization"), tf_(*this) {
    mapped_ = declare_parameter("localization.use_prior_map", false);
    global_ = declare_parameter<std::string>("global_frame", "map");
    imu_ = declare_parameter<std::string>("imu_frame", "imu");
    voxel_ = declare_parameter("localization.voxel_size", 0.2);
    radius_ = declare_parameter("localization.local_radius", 30.0);
    corr_ = declare_parameter("localization.max_correspondence_distance", 1.0);
    fitness_ = declare_parameter("localization.fitness_threshold", 0.1);
    interval_ = declare_parameter("localization.update_interval", 1.0);
    stale_ = declare_parameter("localization.max_match_age", 5.0);
    iterations_ = declare_parameter("localization.max_iterations", 30);
    if (voxel_ <= 0 || radius_ <= 0 || corr_ <= 0 || fitness_ <= 0 ||
        interval_ <= 0 || stale_ <= interval_ || iterations_ < 1)
      throw std::runtime_error("Invalid localization parameters");
    odom_pub_ = create_publisher<Odom>("/lio/odom", 10);
    cloud_odom_pub_ = create_publisher<Odom>("/lio/cloud_odom", 10);
    cloud_pub_ = create_publisher<PC>("/lio/cloud_world", 5);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/lio/path", 1);
    map_pub_ = create_publisher<PC>("/lio/global_map",
                                    rclcpp::QoS(1).transient_local());
    if (mapped_) {
      std::string file =
          declare_parameter<std::string>("localization.map_file", "");
      if (pcl::io::loadPCDFile(file, *prior_) < 0 || prior_->empty())
        throw std::runtime_error("Cannot load prior map: " + file);
      prior_ = downsample(prior_);
      PC msg;
      pcl::toROSMsg(*prior_, msg);
      msg.header.frame_id = global_;
      msg.header.stamp = now();
      map_pub_->publish(msg);
      init_sub_ =
          create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
              "/initialpose", 10,
              [this](
                  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr
                      m) {
                if (m->header.frame_id != global_) {
                  RCLCPP_ERROR(get_logger(), "Initial pose must be in %s",
                               global_.c_str());
                  return;
                }
                try {
                  Mat p = matrix(m->pose.pose);
                  if (!p.allFinite())
                    return;
                  std::lock_guard<std::mutex> lock(mutex_);
                  initial_ = p;
                  have_initial_ = true;
                  ready_ = false;
                  ++generation_;
                  job_.reset();
                  last_job_ = -1e9;
                  path_.poses.clear();
                } catch (const std::exception &e) {
                  RCLCPP_ERROR(get_logger(), "%s", e.what());
                }
              });
      worker_ = std::thread(&Localization::registration, this);
      RCLCPP_INFO(get_logger(),
                  "Waiting for /initialpose in %s; prior-map matching is "
                  "required before publishing localization",
                  global_.c_str());
    }
    odom_sub_ = create_subscription<Odom>(
        "/elevator_lio/odom", 10, [this](Odom::ConstSharedPtr m) {
          int64_t key = rclcpp::Time(m->header.stamp).nanoseconds();
          odoms_[key] = *m;
          while (odoms_.size() > 30)
            odoms_.erase(odoms_.begin());
          pair(key);
        });
    cloud_sub_ = create_subscription<PC>(
        "/elevator_lio/cloud_world", rclcpp::SensorDataQoS().keep_last(10),
        [this](PC::ConstSharedPtr m) {
          int64_t key = rclcpp::Time(m->header.stamp).nanoseconds();
          clouds_[key] = *m;
          while (clouds_.size() > 30)
            clouds_.erase(clouds_.begin());
          pair(key);
        });
  }
  ~Localization() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      quit_ = true;
      cv_.notify_one();
    }
    if (worker_.joinable())
      worker_.join();
  }
};
int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<Localization>());
  } catch (const std::exception &e) {
    std::cerr << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
