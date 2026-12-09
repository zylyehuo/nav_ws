#include <gtest/gtest.h>
#include <cstring>
#include <limits>
#include "preprocess.h"

namespace
{
struct Sample
{
  float x, y, z, intensity;
  uint16_t ring;
  double timestamp;
};

sensor_msgs::msg::PointCloud2::UniquePtr make_cloud(const std::vector<Sample> &points)
{
  auto msg = std::make_unique<sensor_msgs::msg::PointCloud2>();
  msg->header.stamp.sec = 1778658048;
  msg->header.stamp.nanosec = 220000000;
  msg->height = 1;
  msg->width = points.size();
  msg->point_step = 26;  // The bag packs an unaligned float64 at offset 18.
  msg->row_step = msg->point_step * msg->width;
  msg->is_bigendian = false;
  msg->is_dense = false;
  using Field = sensor_msgs::msg::PointField;
  const char *names[] = {"x", "y", "z", "intensity", "ring", "timestamp"};
  const uint32_t offsets[] = {0, 4, 8, 12, 16, 18};
  const uint8_t types[] = {Field::FLOAT32, Field::FLOAT32, Field::FLOAT32,
                           Field::FLOAT32, Field::UINT16, Field::FLOAT64};
  for (size_t i = 0; i < 6; ++i)
  {
    Field field;
    field.name = names[i];
    field.offset = offsets[i];
    field.datatype = types[i];
    field.count = 1;
    msg->fields.push_back(field);
  }
  msg->data.resize(msg->row_step);
  for (size_t i = 0; i < points.size(); ++i)
  {
    auto *data = msg->data.data() + i * msg->point_step;
    const auto &p = points[i];
    std::memcpy(data, &p.x, 4);
    std::memcpy(data + 4, &p.y, 4);
    std::memcpy(data + 8, &p.z, 4);
    std::memcpy(data + 12, &p.intensity, 4);
    std::memcpy(data + 16, &p.ring, 2);
    std::memcpy(data + 18, &p.timestamp, 8);
  }
  return msg;
}

class RoboSensePreprocess : public ::testing::Test
{
protected:
  void SetUp() override
  {
    preprocess.set(false, RSLIDAR, 0.5, 1);
    preprocess.N_SCANS = 32;
    preprocess.time_unit = SEC;
  }
  Preprocess preprocess;
  PointCloudXYZI::Ptr result{new PointCloudXYZI};
};

TEST_F(RoboSensePreprocess, PreservesAbsoluteTimesAndSortsOrganizedPackedCloud)
{
  const double start = 1778658048.2195;
  auto cloud = make_cloud({
    {1, 0, 0, 10, 8, start + 0.0005},
    {2, 0, 0, 20, 31, start},
    {3, 0, 0, 30, 0, start + 0.1},
    {4, 0, 0, 40, 16, start + 0.05},
  });
  cloud->height = 2;
  cloud->width = 2;
  cloud->row_step = 52;
  EXPECT_DOUBLE_EQ(preprocess.process(cloud, result), start);
  ASSERT_EQ(result->size(), 4u);
  EXPECT_FLOAT_EQ(result->front().x, 2.0f);
  EXPECT_FLOAT_EQ(result->front().curvature, 0.0f);
  EXPECT_NEAR(result->at(1).curvature, 0.5, 0.0003);
  EXPECT_FLOAT_EQ(result->back().intensity, 30.0f);
  EXPECT_NEAR(result->back().curvature, 100.0, 0.0003);
}

TEST_F(RoboSensePreprocess, FiltersInvalidReturnsAndKeepsRing31)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  auto cloud = make_cloud({
    {1, 0, 0, 12, 31, 1778658048.22},
    {nan, 0, 0, 12, 0, 1778658048.23},
    {1, 0, 0, 12, 32, 1778658048.24},
    {0.1, 0, 0, 12, 0, 1778658048.25},
    {1, 0, 0, 12, 0, inf},
    {1, 0, 0, nan, 0, 1778658048.26},
  });
  preprocess.process(cloud, result);
  ASSERT_EQ(result->size(), 1u);
  EXPECT_FLOAT_EQ(result->front().curvature, 0.0f);
}

TEST_F(RoboSensePreprocess, DownsamplingDoesNotChangeTimeOrigin)
{
  const double start = 1778658048.2195;
  preprocess.point_filter_num = 2;
  auto cloud = make_cloud({
    {1, 0, 0, 10, 0, start + 0.01},
    {2, 0, 0, 20, 1, start},
    {3, 0, 0, 30, 2, start + 0.05},
  });
  EXPECT_DOUBLE_EQ(preprocess.process(cloud, result), start);
  ASSERT_EQ(result->size(), 2u);
  EXPECT_NEAR(result->front().curvature, 10.0, 0.0003);
  EXPECT_NEAR(result->back().curvature, 50.0, 0.0003);
}

TEST_F(RoboSensePreprocess, RejectsMissingOrWrongTimestampField)
{
  auto cloud = make_cloud({{1, 0, 0, 10, 0, 1778658048.22}});
  preprocess.process(cloud, result);
  ASSERT_FALSE(result->empty());
  cloud->fields.back().datatype = sensor_msgs::msg::PointField::FLOAT32;
  preprocess.process(cloud, result);
  EXPECT_TRUE(result->empty());
  cloud->fields.pop_back();
  preprocess.process(cloud, result);
  EXPECT_TRUE(result->empty());
}

TEST_F(RoboSensePreprocess, HandlesEmptyCloudAndRejectsWrongTimeUnit)
{
  auto empty = make_cloud({});
  EXPECT_DOUBLE_EQ(preprocess.process(empty, result), rclcpp::Time(empty->header.stamp).seconds());
  EXPECT_TRUE(result->empty());
  auto cloud = make_cloud({{1, 0, 0, 10, 0, 1778658048.22}});
  preprocess.time_unit = NS;
  preprocess.process(cloud, result);
  EXPECT_TRUE(result->empty());
}

TEST_F(RoboSensePreprocess, IgnoresCorruptTimestampsWhenChoosingScanStart)
{
  const double start = 1778658048.22;
  auto cloud = make_cloud({
    {1, 0, 0, 10, 0, 0.0},
    {2, 0, 0, 10, 1, start},
    {3, 0, 0, 10, 2, start + 0.05},
    {4, 0, 0, 10, 3, start + 0.1},
    {5, 0, 0, 10, 4, start + 30.0},
  });
  EXPECT_DOUBLE_EQ(preprocess.process(cloud, result), start);
  ASSERT_EQ(result->size(), 3u);
  EXPECT_FLOAT_EQ(result->front().x, 2.0f);
  EXPECT_NEAR(result->back().curvature, 100.0, 0.0003);
}

TEST_F(RoboSensePreprocess, RejectsIncompletePacketTailThenRecovers)
{
  const double start = 1778658048.22;
  std::vector<Sample> points(57600, Sample{1, 0, 0, 10, 0, 0.0});
  for (size_t i = 0; i < 44; ++i)
    points[i].timestamp = start + i * 1.7e-6;
  auto broken = make_cloud(points);
  EXPECT_DOUBLE_EQ(preprocess.process(broken, result), rclcpp::Time(broken->header.stamp).seconds());
  EXPECT_TRUE(result->empty());

  auto valid = make_cloud({{1, 0, 0, 10, 0, start}, {2, 0, 0, 10, 1, start + 0.1}});
  EXPECT_DOUBLE_EQ(preprocess.process(valid, result), start);
  ASSERT_EQ(result->size(), 2u);
  EXPECT_NEAR(result->back().curvature, 100.0, 0.0003);
}
}
