// Copyright (c) 2026 Yiliang Zhou. Apache-2.0.
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>
#include <stdexcept>

class Sensors final : public rclcpp::Node {
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Imu = sensor_msgs::msg::Imu;
  using Field = sensor_msgs::msg::PointField;
  std::string lidar_frame_;
  std::string imu_frame_;
  bool noise_;
  double range_std_, acc_std_, gyro_std_;
  std::mt19937_64 rng_;
  std::normal_distribution<double> normal_{0., 1.};
  rclcpp::Publisher<Cloud>::SharedPtr native_cloud_;
  rclcpp::Publisher<Imu>::SharedPtr native_imu_, imu_, mapping_imu_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;

  template <class T> static void put(std::vector<uint8_t> &data, size_t offset, T value) {
    std::memcpy(data.data() + offset, &value, sizeof(T));
  }

  static float read(const uint8_t *data, bool big_endian) {
    uint8_t bytes[4];
    if (big_endian)
      std::reverse_copy(data, data + 4, bytes);
    else
      std::memcpy(bytes, data, 4);
    float value;
    std::memcpy(&value, bytes, 4);
    return value;
  }

  static Field field(const std::string &name, uint32_t offset, uint8_t datatype) {
    Field f;
    f.name = name;
    f.offset = offset;
    f.datatype = datatype;
    f.count = 1;
    return f;
  }

  void cloudCallback(const Cloud::ConstSharedPtr &m) {
    if (!m->width || !m->height)
      return;
    uint32_t offsets[3];
    for (size_t k = 0; k < 3; ++k) {
      const std::string name = k == 0 ? "x" : k == 1 ? "y" : "z";
      auto f = std::find_if(m->fields.begin(), m->fields.end(),
                            [&](const Field &f) { return f.name == name; });
      if (f == m->fields.end() || f->datatype != Field::FLOAT32 || f->offset + 4 > m->point_step) {
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
                              "Gazebo cloud requires FLOAT32 xyz fields");
        return;
      }
      offsets[k] = f->offset;
    }
    if (m->row_step < uint64_t(m->width) * m->point_step ||
        m->data.size() < uint64_t(m->height) * m->row_step)
      return;
    Cloud out;
    out.header = m->header;
    out.header.frame_id = lidar_frame_;
    out.height = 1;
    out.point_step = 32;
    out.is_dense = true;
    out.is_bigendian = false;
    out.fields = {field("x", 0, 7),          field("y", 4, 7),     field("z", 8, 7),
                  field("intensity", 16, 7), field("ring", 20, 4), field("time", 24, 7)};
    out.data.reserve(size_t(m->width) * m->height * 32);
    for (uint32_t row = 0; row < m->height; ++row)
      for (uint32_t col = 0; col < m->width; ++col) {
        const auto *p = m->data.data() + size_t(row) * m->row_step + size_t(col) * m->point_step;
        float xyz[3];
        for (size_t k = 0; k < 3; ++k)
          xyz[k] = read(p + offsets[k], m->is_bigendian);
        float r2 = xyz[0] * xyz[0] + xyz[1] * xyz[1] + xyz[2] * xyz[2];
        if (!std::isfinite(xyz[0]) || !std::isfinite(xyz[1]) || !std::isfinite(xyz[2]) ||
            !(r2 > .25f))
          continue;
        if (noise_) {
          const float r = std::sqrt(r2);
          const double scale = std::max(.001, r + range_std_ * normal_(rng_)) / r;
          for (auto &x : xyz)
            x = static_cast<float>(x * scale);
        }
        const size_t start = out.data.size();
        out.data.resize(start + 32, 0);
        for (size_t k = 0; k < 3; ++k)
          put(out.data, start + 4 * k, xyz[k]);
        put(out.data, start + 16, 100.f);
        put(out.data, start + 20, static_cast<uint16_t>(row));
      }
    out.width = out.data.size() / 32;
    if (out.width < 2)
      return;
    out.row_step = out.width * 32;
    // Unitree L2 time is relative seconds. All rays in this frame were sampled
    // together, so the zero-initialized time field is their actual offset.
    if (native_cloud_->get_subscription_count())
      native_cloud_->publish(out);
  }

  void imuCallback(const Imu::ConstSharedPtr &input) {
    Imu m = *input;
    m.header.frame_id = "imu";
    if (noise_) {
      for (auto *x : {&m.linear_acceleration.x, &m.linear_acceleration.y, &m.linear_acceleration.z})
        *x += acc_std_ * normal_(rng_);
      for (auto *x : {&m.angular_velocity.x, &m.angular_velocity.y, &m.angular_velocity.z})
        *x += gyro_std_ * normal_(rng_);
    }
    for (auto i : {0, 4, 8}) {
      m.linear_acceleration_covariance[i] = noise_ ? acc_std_ * acc_std_ : 0.;
      m.angular_velocity_covariance[i] = noise_ ? gyro_std_ * gyro_std_ : 0.;
    }
    if (imu_->get_subscription_count())
      imu_->publish(m);
    if (mapping_imu_->get_subscription_count())
      mapping_imu_->publish(m);
    m.header.frame_id = imu_frame_;
    native_imu_->publish(m);
  }

public:
  Sensors() : Node("sensors") {
    const auto lidar_model = declare_parameter<std::string>("lidar_model", "unitree_l2");
    if (lidar_model != "unitree_l2")
      throw std::invalid_argument("Unsupported lidar_model: " + lidar_model);
    lidar_frame_ = declare_parameter<std::string>("lidar_frame", "utlidar_lidar");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "utlidar_imu");
    noise_ = declare_parameter("noise_enabled", true);
    range_std_ = declare_parameter("lidar_range_stddev", .01);
    acc_std_ = declare_parameter("imu_accel_stddev", .02);
    gyro_std_ = declare_parameter("imu_gyro_stddev", .002);
    if (std::min({range_std_, acc_std_, gyro_std_}) < 0)
      throw std::invalid_argument("Negative noise standard deviation");
    rng_.seed(declare_parameter<int64_t>("noise_seed", 42));
    const auto stream = declare_parameter<std::string>("stream", "both");
    if (stream != "both" && stream != "cloud" && stream != "imu")
      throw std::invalid_argument("Invalid sensor stream");
    if (stream != "imu") {
      // Match Unitree L1/L2 ROS 2 SDK publishers: Reliable, Volatile, depth 10.
      native_cloud_ = create_publisher<Cloud>("utlidar/cloud", rclcpp::QoS(10));
      // The internal Gazebo bridge publishes reliable clouds. Request retransmission
      // here as well; losing a raw scan cannot be repaired by downstream LIO QoS.
      cloud_sub_ = create_subscription<Cloud>(
          "sim/lidar_raw", rclcpp::QoS(10).reliable(),
          std::bind(&Sensors::cloudCallback, this, std::placeholders::_1));
    }
    if (stream != "cloud") {
      auto qos = rclcpp::SensorDataQoS().keep_last(200);
      native_imu_ = create_publisher<Imu>("utlidar/imu", rclcpp::QoS(10));
      imu_ = create_publisher<Imu>("data", qos);
      mapping_imu_ = create_publisher<Imu>("imu/data/front", qos);
      imu_sub_ = create_subscription<Imu>(
          "sim/imu_raw", qos, std::bind(&Sensors::imuCallback, this, std::placeholders::_1));
    }
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Sensors>());
  rclcpp::shutdown();
}
