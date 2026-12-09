#pragma once
// Unitree L2 ROS SDK contract: XYZI float32, ring uint16, time float32 seconds
// relative to header.stamp. Independent of ROS runtime and PCL layout.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>
namespace unitree_l2 {
struct Point { float x, y, z, intensity, time; uint16_t ring; };
template<class Message>
bool read(const Message &msg, std::vector<Point> &points, std::string &error) {
  points.clear();
  const char *names[] = {"x", "y", "z", "intensity", "time", "ring"};
  uint32_t offsets[6]{};
  for (int i=0; i<6; ++i) {
    auto f=std::find_if(msg.fields.begin(),msg.fields.end(),[&](const auto &v){return v.name==names[i];});
    const uint8_t type=i==5?4:7; // sensor_msgs/PointField UINT16 / FLOAT32
    const uint32_t size=i==5?2:4;
    if(f==msg.fields.end() || f->datatype!=type || f->count!=1 ||
       f->offset>msg.point_step || size>msg.point_step-f->offset) {
      error=std::string("Unitree L2 invalid/missing field: ")+names[i]; return false;
    }
    offsets[i]=f->offset;
  }
  if(msg.is_bigendian || uint64_t(msg.width)*msg.point_step>msg.row_step ||
     uint64_t(msg.height)*msg.row_step>msg.data.size()) {
    error="Unitree L2 requires valid little-endian PointCloud2 storage";return false;
  }
  points.reserve(size_t(msg.width)*msg.height);
  for(uint32_t row=0;row<msg.height;++row)for(uint32_t col=0;col<msg.width;++col){
    const auto *base=msg.data.data()+size_t(row)*msg.row_step+size_t(col)*msg.point_step;
    Point p{};float *values[]={&p.x,&p.y,&p.z,&p.intensity,&p.time};
    for(int i=0;i<5;++i)std::memcpy(values[i],base+offsets[i],4);
    std::memcpy(&p.ring,base+offsets[5],2);
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
       !std::isfinite(p.intensity)||!std::isfinite(p.time)||p.time<0)continue;
    points.push_back(p);
  }
  std::sort(points.begin(),points.end(),[](const Point &a,const Point &b){return a.time<b.time;});
  error.clear();return true;
}
} // namespace unitree_l2
