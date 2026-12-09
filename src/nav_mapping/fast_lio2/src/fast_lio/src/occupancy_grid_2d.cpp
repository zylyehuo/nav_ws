#include "occupancy_grid_2d.hpp"
#include <Eigen/Geometry>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_set>
#include <unistd.h>

namespace fastlio {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr float kHit = 0.84729786f;   // logit(0.7)
constexpr float kMiss = -0.40546511f; // logit(0.4)
constexpr float kMin = -2.0f, kMax = 3.5f;
float unknown() { return std::numeric_limits<float>::quiet_NaN(); }

std::string fingerprint(const std::vector<float> &cells) {
    uint64_t value = 14695981039346656037ULL;
    const auto *bytes = reinterpret_cast<const unsigned char *>(cells.data());
    for (std::size_t i = 0; i < cells.size() * sizeof(float); ++i)
        value = (value ^ bytes[i]) * 1099511628211ULL;
    return std::to_string(value);
}

std::vector<double> parameters(const Grid2DConfig &c) {
    return {c.min_height, c.max_height, c.min_range, c.max_range,
            c.voxel_size, c.resolution, c.angle_resolution_deg};
}

void replace_file(const std::string &temp, const std::string &dest) {
    if (std::rename(temp.c_str(), dest.c_str()) != 0)
        throw std::runtime_error("Cannot replace " + dest);
}
}  // namespace

OccupancyGrid2D::OccupancyGrid2D(const Grid2DConfig &config) : config_(config) {
    for (double p : parameters(config))
        if (!std::isfinite(p)) throw std::runtime_error("Non-finite mapping_2d parameter");
    if (!(config.min_height < config.max_height && config.min_height >= -10 && config.max_height <= 10 && config.min_range >= 0 &&
          config.max_range > config.min_range && config.max_range <= 200 &&
          config.resolution >= 0.01 && config.resolution <= 2 &&
          config.voxel_size >= 0.01 && config.voxel_size <= 2 &&
          config.angle_resolution_deg >= 0.05 && config.angle_resolution_deg <= 5 &&
          config.max_cells >= 4096 && config.max_cells <= 100000000))
        throw std::runtime_error("Invalid mapping_2d height/range/resolution/voxel/angle/max_cells");
    if (!config.body_box_min.allFinite() || !config.body_box_max.allFinite() ||
        !(config.body_box_min.array() < config.body_box_max.array()).all())
        throw std::runtime_error("mapping_2d.body_box.min/max must be finite and min < max on each axis");
}

std::size_t OccupancyGrid2D::index(int x, int y) const {
    return static_cast<std::size_t>(y - min_y_) * width_ + x - min_x_;
}

bool OccupancyGrid2D::grow(int x0, int y0, int x1, int y1) {
    if (width_) {
        x0 = std::min(x0, min_x_); y0 = std::min(y0, min_y_);
        x1 = std::max(x1, min_x_ + width_ - 1); y1 = std::max(y1, min_y_ + height_ - 1);
    }
    // Grow in tiles to avoid copying the grid on every moving scan.
    x0 = static_cast<int>(std::floor(x0 / 64.0)) * 64;
    y0 = static_cast<int>(std::floor(y0 / 64.0)) * 64;
    x1 = static_cast<int>(std::floor(x1 / 64.0)) * 64 + 63;
    y1 = static_cast<int>(std::floor(y1 / 64.0)) * 64 + 63;
    const int w = x1 - x0 + 1, h = y1 - y0 + 1;
    if (static_cast<uint64_t>(w) * h > config_.max_cells) return false;
    if (w == width_ && h == height_ && x0 == min_x_ && y0 == min_y_) return true;
    std::vector<float> next(static_cast<std::size_t>(w) * h, unknown());
    for (int y = 0; y < height_; ++y)
        std::copy_n(cells_.begin() + static_cast<std::size_t>(y) * width_, width_,
                    next.begin() + static_cast<std::size_t>(y + min_y_ - y0) * w + min_x_ - x0);
    cells_.swap(next); min_x_ = x0; min_y_ = y0; width_ = w; height_ = h;
    return true;
}

bool OccupancyGrid2D::insert(const Input &cloud, const Eigen::Matrix3d &rotation,
                           const Eigen::Vector3d &origin, const Eigen::Vector3d &gravity,
                           Cloud &slice_world, Cloud &slice_2d,
                           const Eigen::Matrix3d &body_R_lidar, const Eigen::Vector3d &body_t_lidar) {
    slice_world.clear(); slice_2d.clear();
    if (!gravity.allFinite() || gravity.norm() < 1 || !origin.allFinite() || !rotation.allFinite())
        return false;
    if (config_.body_box_enabled && (!body_R_lidar.allFinite() || !body_t_lidar.allFinite())) return false;
    const Eigen::Vector3d up = -gravity.normalized();
    if (!initialized_) {
        Eigen::Vector3d x = Eigen::Vector3d::UnitX() - up.x() * up;
        if (x.norm() < 0.1) x = Eigen::Vector3d::UnitY() - up.y() * up;
        world_R_grid_.col(0) = x.normalized();
        world_R_grid_.col(1) = up.cross(world_R_grid_.col(0));
        world_R_grid_.col(2) = up;
        world_t_grid_ = origin;
        initialized_ = true;
    }
    const Eigen::Vector3d sensor = world_R_grid_.transpose() * (origin - world_t_grid_);
    // Bound integer coordinates before flooring/casting (also bounds ray arithmetic).
    if ((sensor.head<2>().array().abs() / config_.resolution > 1e8).any()) return false;
    struct Sample { Eigen::Vector3d world, grid; double distance; float intensity; };
    std::map<std::array<int, 3>, Sample> voxels;
    for (const auto &p : cloud) {
        const Eigen::Vector3d local(p.x, p.y, p.z);
        if (!local.allFinite()) continue;
        if (config_.body_box_enabled) {
            const Eigen::Vector3d body=body_R_lidar*local+body_t_lidar;
            if ((body.array() >= config_.body_box_min.array()).all() &&
                (body.array() <= config_.body_box_max.array()).all()) continue;
        }
        const Eigen::Vector3d delta = rotation * local;
        const double h = up.dot(delta);
        const double range = (delta - h * up).norm();
        if (h < config_.min_height || h > config_.max_height ||
            range < config_.min_range || range > config_.max_range) continue;
        const Eigen::Vector3d world = origin + delta;
        const Eigen::Vector3d grid = world_R_grid_.transpose() * (world - world_t_grid_);
        // Voxelize in scan-relative horizontal coordinates, retain an actual nearest return.
        const Eigen::Vector3d relative = world_R_grid_.transpose() * delta;
        if ((relative.array().abs() / config_.voxel_size > 1e8).any()) continue;
        const std::array<int, 3> key{{static_cast<int>(std::floor(relative.x()/config_.voxel_size)),
            static_cast<int>(std::floor(relative.y()/config_.voxel_size)),
            static_cast<int>(std::floor(relative.z()/config_.voxel_size))}};
        auto it = voxels.find(key);
        if (it == voxels.end() || range < it->second.distance)
            voxels[key] = {world, grid, range, p.intensity};
    }
    const int bins = static_cast<int>(std::ceil(360 / config_.angle_resolution_deg));
    std::vector<const Sample *> nearest(bins, nullptr);
    for (const auto &entry : voxels) {
        const Sample &s = entry.second;
        pcl::PointXYZI p{};
        p.x=s.world.x(); p.y=s.world.y(); p.z=s.world.z(); p.intensity=s.intensity;
        slice_world.push_back(p);
        p.x=s.grid.x(); p.y=s.grid.y(); p.z=0;
        slice_2d.push_back(p);
        const Eigen::Vector3d delta = s.grid - sensor;
        const int bin = std::min(bins-1, static_cast<int>((std::atan2(delta.y(),delta.x())+kPi)/(2*kPi)*bins));
        if (!nearest[bin] || s.distance < nearest[bin]->distance) nearest[bin] = &s;
    }
    const auto cell = [this](double x) { return static_cast<int>(std::floor(x/config_.resolution)); };
    const int sx=cell(sensor.x()), sy=cell(sensor.y());
    // Include the whole clear disk even when the slice has no valid returns.
    const int clear_x0=cell(sensor.x()-config_.min_range), clear_x1=cell(sensor.x()+config_.min_range);
    const int clear_y0=cell(sensor.y()-config_.min_range), clear_y1=cell(sensor.y()+config_.min_range);
    int x0=clear_x0, x1=clear_x1, y0=clear_y0, y1=clear_y1;
    for (const Sample *s : nearest) if (s) {
        x0=std::min(x0,cell(s->grid.x())); x1=std::max(x1,cell(s->grid.x()));
        y0=std::min(y0,cell(s->grid.y())); y1=std::max(y1,cell(s->grid.y()));
    }
    if (!grow(x0,y0,x1,y1)) return false;
    std::unordered_set<std::size_t> hits, misses;
    for (const Sample *s : nearest) if (s) hits.insert(index(cell(s->grid.x()),cell(s->grid.y())));
    for (const Sample *s : nearest) if (s) {
        const int ex=cell(s->grid.x()), ey=cell(s->grid.y());
        const int dx=std::abs(ex-sx), dy=-std::abs(ey-sy), step_x=sx<ex?1:-1, step_y=sy<ey?1:-1;
        int x=sx, y=sy, error=dx+dy;
        while (x!=ex || y!=ey) {
            const auto i=index(x,y);
            // Another observed hit on this ray blocks clearing behind it.
            if (hits.count(i)) break;
            const double distance=std::hypot((x+0.5)*config_.resolution-sensor.x(),
                                             (y+0.5)*config_.resolution-sensor.y());
            if (distance >= config_.min_range) misses.insert(i);
            const int e2=2*error;
            if (e2>=dy) { error+=dy; x+=step_x; }
            if (e2<=dx) { error+=dx; y+=step_y; }
        }
    }
    for (auto i : misses) cells_[i]=std::max(kMin,(std::isnan(cells_[i])?0:cells_[i])+kMiss);
    for (auto i : hits) cells_[i]=std::min(kMax,(std::isnan(cells_[i])?0:cells_[i])+kHit);
    // Force free immediately, including stale occupied cells and cells without rays.
    // This is accumulated evidence, not a permanent mask: later hits can update it.
    if (config_.min_range > 0) {
        const double radius_squared=config_.min_range*config_.min_range;
        for (int y=clear_y0; y<=clear_y1; ++y) for (int x=clear_x0; x<=clear_x1; ++x) {
            const double dx=(x+0.5)*config_.resolution-sensor.x();
            const double dy=(y+0.5)*config_.resolution-sensor.y();
            if (dx*dx+dy*dy <= radius_squared) cells_[index(x,y)]=kMin;
        }
    }
    return true;
}

std::vector<int8_t> OccupancyGrid2D::occupancy() const {
    std::vector<int8_t> result; result.reserve(cells_.size());
    for (float l : cells_)
        result.push_back(std::isnan(l) ? -1 : static_cast<int8_t>(std::lround(100/(1+std::exp(-l)))));
    return result;
}

std::string OccupancyGrid2D::prefix(const std::string &pcd) {
    return (pcd.size()>=4 && pcd.substr(pcd.size()-4)==".pcd" ? pcd.substr(0,pcd.size()-4) : pcd) + "_2d";
}

void OccupancyGrid2D::save(const std::string &pcd, const std::string &pcd_fingerprint) const {
    if (!initialized_ || cells_.empty()) throw std::runtime_error("2D map has no initialized grid yet");
    const std::string base=prefix(pcd), temp=".tmp."+std::to_string(getpid());
    const std::array<std::string,3> suffixes{{".pgm", ".yaml", ".state"}};
    try {
        std::ofstream pgm(base+".pgm"+temp,std::ios::binary);
        pgm.exceptions(std::ios::failbit | std::ios::badbit);
        pgm << "P5\n" << width_ << ' ' << height_ << "\n255\n";
        const auto values=occupancy();
        for (int y=height_-1;y>=0;--y) for (int x=0;x<width_;++x) {
            const int v=values[static_cast<std::size_t>(y)*width_+x];
            // 128 is between free/occupied thresholds for trinary map loading.
            const unsigned char pixel=v<0?128:(v>=65?0:(v<=35?254:128));
            pgm.write(reinterpret_cast<const char *>(&pixel),1);
        }
        pgm.close();
        YAML::Node map;
        map["image"]=base.substr(base.find_last_of('/')+1)+".pgm";
        map["mode"]="trinary"; map["resolution"]=config_.resolution;
        map["origin"]=std::vector<double>{min_x_*config_.resolution,min_y_*config_.resolution,0};
        map["negate"]=0; map["occupied_thresh"]=0.65; map["free_thresh"]=0.35;
        std::ofstream yaml(base+".yaml"+temp);
        yaml.exceptions(std::ios::failbit | std::ios::badbit); yaml << map; yaml.close();
        YAML::Node header;
        header["version"]=1; header["frame_id"]="map_2d"; header["parent_frame"]="map";
        header["parameters"]=parameters(config_);
        header["body_box"]["enabled"]=config_.body_box_enabled;
        header["body_box"]["min"]=std::vector<double>{config_.body_box_min.x(),config_.body_box_min.y(),config_.body_box_min.z()};
        header["body_box"]["max"]=std::vector<double>{config_.body_box_max.x(),config_.body_box_max.y(),config_.body_box_max.z()};
        header["min_x"]=min_x_; header["min_y"]=min_y_;
        header["width"]=width_; header["height"]=height_;
        std::vector<double> r, t;
        for(int i=0;i<3;++i) { t.push_back(world_t_grid_[i]); for(int j=0;j<3;++j) r.push_back(world_R_grid_(i,j)); }
        header["world_R_grid"]=r; header["world_t_grid"]=t;
        header["pcd_fingerprint"]=pcd_fingerprint;
        header["cells_fingerprint"]=fingerprint(cells_);
        YAML::Emitter out; out << header;
        std::ofstream state(base+".state"+temp,std::ios::binary);
        state.exceptions(std::ios::failbit | std::ios::badbit);
        // Same-platform native float32 state; header length is ASCII for inspection.
        state << "FLIO2D1\n" << out.size() << '\n';
        state.write(out.c_str(),out.size());
        state.write(reinterpret_cast<const char *>(cells_.data()),cells_.size()*sizeof(float));
        state.close();
        for (const auto &s : suffixes) replace_file(base+s+temp,base+s);
    } catch (...) {
        for (const auto &s : suffixes) std::remove((base+s+temp).c_str());
        throw;
    }
}

bool OccupancyGrid2D::load(const std::string &pcd, const std::string &pcd_fingerprint) {
    const auto path=prefix(pcd)+".state";
    if (access(path.c_str(),F_OK)!=0) return false;
    try {
        std::ifstream in(path,std::ios::binary); in.exceptions(std::ios::failbit | std::ios::badbit);
        std::string magic; std::getline(in,magic);
        if(magic!="FLIO2D1") throw std::runtime_error("wrong format");
        std::size_t length=0; in>>length;
        if(in.get()!='\n' || length>65536 || !length) throw std::runtime_error("bad header length");
        std::string text(length,'\0'); in.read(&text[0],length);
        const auto h=YAML::Load(text);
        // Accept the old parent name without changing the saved grid transform.
        const auto parent=h["parent_frame"].as<std::string>();
        if(h["version"].as<int>()!=1 || h["frame_id"].as<std::string>()!="map_2d" ||
           (parent!="map" && parent!="camera_init") || pcd_fingerprint.empty() ||
           h["pcd_fingerprint"].as<std::string>()!=pcd_fingerprint)
            throw std::runtime_error("PCD fingerprint/frame mismatch");
        const auto saved=h["parameters"].as<std::vector<double>>(), current=parameters(config_);
        if(saved.size()!=current.size()) throw std::runtime_error("bad parameters");
        for(std::size_t i=0;i<saved.size();++i)
            if(!std::isfinite(saved[i]) || std::abs(saved[i]-current[i])>1e-9)
                throw std::runtime_error("mapping_2d parameters differ from saved map; use original parameters");
        const auto box=h["body_box"];
        const bool box_enabled=box ? box["enabled"].as<bool>() : false;
        if (box_enabled!=config_.body_box_enabled)
            throw std::runtime_error("mapping_2d.body_box.enabled differs from saved map (old states have no body box)");
        if (box_enabled) {
            const auto lower=box["min"].as<std::vector<double>>(), upper=box["max"].as<std::vector<double>>();
            if (lower.size()!=3 || upper.size()!=3) throw std::runtime_error("invalid saved body box");
            for (int i=0;i<3;++i)
                if (!std::isfinite(lower[i]) || !std::isfinite(upper[i]) ||
                    std::abs(lower[i]-config_.body_box_min[i])>1e-9 ||
                    std::abs(upper[i]-config_.body_box_max[i])>1e-9)
                    throw std::runtime_error("mapping_2d.body_box min/max differ from saved map; use original parameters");
        }
        const int w=h["width"].as<int>(), height=h["height"].as<int>();
        const int x=h["min_x"].as<int>(), y=h["min_y"].as<int>();
        if(w<=0 || height<=0 || static_cast<uint64_t>(w)*height>config_.max_cells ||
           std::abs(static_cast<int64_t>(x))>1e8 || std::abs(static_cast<int64_t>(y))>1e8)
            throw std::runtime_error("bad grid extent or max_cells too small");
        const auto r=h["world_R_grid"].as<std::vector<double>>(), t=h["world_t_grid"].as<std::vector<double>>();
        if(r.size()!=9 || t.size()!=3) throw std::runtime_error("bad transform dimensions");
        Eigen::Matrix3d rotation; Eigen::Vector3d origin;
        for(int i=0;i<3;++i) { origin[i]=t[i]; for(int j=0;j<3;++j) rotation(i,j)=r[3*i+j]; }
        if(!rotation.allFinite() || !origin.allFinite() ||
           !(rotation.transpose()*rotation).isApprox(Eigen::Matrix3d::Identity(),1e-6) ||
           std::abs(rotation.determinant()-1)>1e-6) throw std::runtime_error("invalid fixed frame");
        std::vector<float> cells(static_cast<std::size_t>(w)*height);
        in.read(reinterpret_cast<char *>(cells.data()),cells.size()*sizeof(float));
        if(in.peek()!=EOF || fingerprint(cells)!=h["cells_fingerprint"].as<std::string>())
            throw std::runtime_error("corrupt cell data");
        for(float l:cells) if(!std::isnan(l) && (!std::isfinite(l) || l<kMin || l>kMax))
            throw std::runtime_error("invalid probability");
        cells_.swap(cells); min_x_=x; min_y_=y; width_=w; height_=height;
        world_R_grid_=rotation; world_t_grid_=origin; initialized_=true;
        return true;
    } catch(const std::exception &e) { throw std::runtime_error("Cannot restore "+path+": "+e.what()); }
}
} // namespace fastlio
