#include "occupancy_grid_2d.hpp"
#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <fstream>
#include <iterator>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

using fastlio::OccupancyGrid2D;
using fastlio::Grid2DConfig;
namespace {
OccupancyGrid2D::Input points(std::initializer_list<Eigen::Vector3d> input) {
    OccupancyGrid2D::Input result;
    for (const auto &v : input) {
        pcl::PointXYZINormal p{}; p.x=v.x(); p.y=v.y(); p.z=v.z(); result.push_back(p);
    }
    return result;
}
void add(OccupancyGrid2D &grid, const OccupancyGrid2D::Input &cloud,
         const Eigen::Vector3d &origin=Eigen::Vector3d::Zero()) {
    OccupancyGrid2D::Cloud a,b;
    ASSERT_TRUE(grid.insert(cloud,Eigen::Matrix3d::Identity(),origin,{0,0,-9.81},a,b));
}
int value(const OccupancyGrid2D &grid,double x,double y) {
    const int ix=static_cast<int>(std::floor(x/grid.resolution()))-grid.min_x();
    const int iy=static_cast<int>(std::floor(y/grid.resolution()))-grid.min_y();
    if(ix<0 || iy<0 || ix>=grid.width() || iy>=grid.height()) return -1;
    return grid.occupancy()[static_cast<std::size_t>(iy)*grid.width()+ix];
}
struct TempMap {
    std::string path="/tmp/fastlio_grid_2d_"+std::to_string(getpid())+".pcd";
    ~TempMap() {
        for(const auto *s:{".pgm",".yaml",".state"})
            std::remove((OccupancyGrid2D::prefix(path)+s).c_str());
    }
};
}

TEST(OccupancyGrid2D, GravitySliceFollowsLidarHeightAndUsesFullRotation) {
    OccupancyGrid2D grid{Grid2DConfig{}};
    const Eigen::Matrix3d r=Eigen::AngleAxisd(.25,Eigen::Vector3d::UnitY()).toRotationMatrix();
    const auto cloud=points({{2,0,.1},{2,0,-.1},{2,0,.21},{2,0,-.21},{11,0,0},{.1,0,0},
                            {std::numeric_limits<double>::quiet_NaN(),0,0}});
    OccupancyGrid2D::Cloud slice, flat;
    ASSERT_TRUE(grid.insert(cloud,r,{10,20,3},r*Eigen::Vector3d(0,0,-9.81),slice,flat));
    ASSERT_EQ(slice.size(),2u);
    EXPECT_TRUE(grid.rotation().col(2).isApprox(r.col(2),1e-8));
    const auto fixed=grid.translation(); const auto fixed_r=grid.rotation();
    ASSERT_TRUE(grid.insert(cloud,r,{10,20,5},r*Eigen::Vector3d(0,0,-9.81),slice,flat));
    ASSERT_EQ(slice.size(),2u);
    for (const auto &p:flat) EXPECT_FLOAT_EQ(p.z,0);
    EXPECT_TRUE(grid.translation().isApprox(fixed)); EXPECT_TRUE(grid.rotation().isApprox(fixed_r));
    for(const auto &p:slice)
        EXPECT_LE(std::abs(r.col(2).dot(Eigen::Vector3d(p.x,p.y,p.z)-Eigen::Vector3d(10,20,5))),.201);
}

TEST(OccupancyGrid2D, NearestReturnsOnlyAndUnobservedDirectionsStayUnknown) {
    OccupancyGrid2D grid{Grid2DConfig{}};
    for(int i=0;i<3;++i) add(grid,points({{2.05,0.01,0},{4.05,0.01,0},{0,2,1}}));
    EXPECT_GT(value(grid,2.05,.01),65);
    EXPECT_LT(value(grid,1.05,.01),35); EXPECT_GE(value(grid,1.05,.01),0);
    EXPECT_EQ(value(grid,3.05,.01),-1); // behind first return
    EXPECT_GE(value(grid,.05,.05),0); // min_range disk is explicitly free
    EXPECT_LE(value(grid,.05,.05),35);
    EXPECT_EQ(value(grid,.05,1.05),-1); // filtered high return
    const auto before=grid.occupancy(); add(grid,{});
    EXPECT_EQ(grid.occupancy(),before);
}

TEST(OccupancyGrid2D, MinRangeClearsUnknownWithoutReturnsAndLeavesOutsideUnknown) {
    Grid2DConfig c; c.resolution=.05;
    OccupancyGrid2D grid(c);
    add(grid,{});
    const auto data=grid.occupancy();
    int cleared=0;
    for (int y=0; y<grid.height(); ++y) for (int x=0; x<grid.width(); ++x) {
        const double wx=(x+grid.min_x()+.5)*c.resolution;
        const double wy=(y+grid.min_y()+.5)*c.resolution;
        const int v=data[static_cast<std::size_t>(y)*grid.width()+x];
        if (wx*wx+wy*wy<=c.min_range*c.min_range) {
            EXPECT_GE(v,0); EXPECT_LE(v,35); ++cleared;
        } else EXPECT_EQ(v,-1);
    }
    EXPECT_GT(cleared,0);
    c.min_range=0;
    OccupancyGrid2D disabled(c); add(disabled,{});
    for (int v:disabled.occupancy()) EXPECT_EQ(v,-1);
}

TEST(OccupancyGrid2D, MinRangeFollowsSensorAndClearsOccupiedButDoesNotPermanentlyMask) {
    OccupancyGrid2D grid{Grid2DConfig{}};
    const auto wall=points({{2.05,.05,0}});
    for (int i=0;i<5;++i) add(grid,wall);
    ASSERT_GT(value(grid,2.05,.05),65);
    add(grid,{}, {2.05,.05,1.0});
    EXPECT_GE(value(grid,2.05,.05),0); EXPECT_LE(value(grid,2.05,.05),35);
    // An unobserved cell outside the moved disk remains unknown.
    EXPECT_EQ(value(grid,2.05,.45),-1);
    for (int i=0;i<5;++i) add(grid,wall);
    EXPECT_GT(value(grid,2.05,.05),65);
}

TEST(OccupancyGrid2D, EachCellGetsAtMostOneHitPerFrame) {
    OccupancyGrid2D grid{Grid2DConfig{}};
    OccupancyGrid2D::Input cloud;
    for(int i=0;i<100;++i) cloud+=points({{2.05,.01,0},{2.05,.04,.1}});
    add(grid,cloud);
    EXPECT_EQ(value(grid,2.05,.01),70);
}

TEST(OccupancyGrid2D, BodyBoxUsesImuExtrinsicsBeforeProjectionAndDoesNotMutateInput) {
    Grid2DConfig c; c.voxel_size=.01; c.body_box_enabled=true;
    c.body_box_min={.75,.75,-.25}; c.body_box_max={1.25,1.25,.25};
    const Eigen::Matrix3d body_R_lidar=Eigen::AngleAxisd(std::acos(-1)/2,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d body_t_lidar(1,0,.125);
    const Eigen::Matrix3d world_R_lidar=Eigen::AngleAxisd(.25,Eigen::Vector3d::UnitY()).toRotationMatrix();
    const Eigen::Vector3d origin(10,20,3);
    const auto cloud=points({{1,0,0},{1.25,0,0},{1,0,.125},{1,0,.15},{1.5,0,0},{0,1,0}});
    OccupancyGrid2D grid(c); OccupancyGrid2D::Cloud slice,flat;
    ASSERT_TRUE(grid.insert(cloud,world_R_lidar,origin,world_R_lidar*Eigen::Vector3d(0,0,-9.81),
                            slice,flat,body_R_lidar,body_t_lidar));
    ASSERT_EQ(slice.size(),3u); ASSERT_EQ(flat.size(),3u);
    for (std::size_t i=0;i<slice.size();++i) {
        const auto &p=slice[i];
        const Eigen::Vector3d lidar=world_R_lidar.transpose()*(Eigen::Vector3d(p.x,p.y,p.z)-origin);
        const Eigen::Vector3d body=body_R_lidar*lidar+body_t_lidar;
        EXPECT_FALSE((body.array()>=c.body_box_min.array()-1e-5).all() &&
                     (body.array()<=c.body_box_max.array()+1e-5).all());
        EXPECT_FLOAT_EQ(flat[i].z,0);
    }
    EXPECT_EQ(cloud.size(),6u); EXPECT_FLOAT_EQ(cloud[0].x,1);
    c.body_box_enabled=false;
    OccupancyGrid2D disabled(c);
    ASSERT_TRUE(disabled.insert(cloud,world_R_lidar,origin,world_R_lidar*Eigen::Vector3d(0,0,-9.81),
                                slice,flat,body_R_lidar,body_t_lidar));
    EXPECT_EQ(slice.size(),6u);
}

TEST(OccupancyGrid2D, BodyBoxOnlyRemovesReturnsWhileMinRangeClearsIndependently) {
    Grid2DConfig c; c.body_box_enabled=true;
    c.body_box_min={-1,-1,-1}; c.body_box_max={1,1,1};
    OccupancyGrid2D grid(c); OccupancyGrid2D::Cloud slice,flat;
    ASSERT_TRUE(grid.insert(points({{.55,.05,0}}),Eigen::Matrix3d::Identity(),{0,0,0},{0,0,-9.81},slice,flat));
    EXPECT_TRUE(slice.empty()); EXPECT_TRUE(flat.empty());
    EXPECT_GE(value(grid,.05,.05),0); EXPECT_LE(value(grid,.05,.05),35);
    EXPECT_EQ(value(grid,.55,.05),-1); // box interior outside min_range is not automatically cleared
}

TEST(OccupancyGrid2D, GrowthPreservesNegativeCoordinatesAndRejectsExcessiveExtent) {
    Grid2DConfig c; c.max_cells=16384;
    OccupancyGrid2D grid(c);
    add(grid,points({{-2.05,-.01,0},{2.05,.01,0}}));
    const int old=value(grid,-2.05,-.01);
    add(grid,points({{-1.05,-.01,0}}),{-1,0,0});
    EXPECT_GT(value(grid,-2.05,-.01),old);
    const auto before=grid.occupancy(); const int x=grid.min_x();
    OccupancyGrid2D::Cloud a,b;
    EXPECT_FALSE(grid.insert(points({{2,0,0}}),Eigen::Matrix3d::Identity(),{10000,0,0},{0,0,-9.81},a,b));
    EXPECT_EQ(before,grid.occupancy()); EXPECT_EQ(x,grid.min_x());
}

TEST(OccupancyGrid2D, SaveRestorePreservesEvidenceFrameAndExportsUnknownCorrectly) {
    TempMap temp; Grid2DConfig c; c.body_box_enabled=true; OccupancyGrid2D grid(c);
    const Eigen::Matrix3d r=Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()).toRotationMatrix();
    OccupancyGrid2D::Cloud a,b;
    for(int i=0;i<4;++i)
        ASSERT_TRUE(grid.insert(points({{2.05,.01,0},{-1.05,-.01,0}}),r,{10,20,5},r*Eigen::Vector3d(0,0,-9.81),a,b));
    grid.save(temp.path,"123");
    OccupancyGrid2D restored(c); ASSERT_TRUE(restored.load(temp.path,"123"));
    EXPECT_EQ(grid.occupancy(),restored.occupancy());
    EXPECT_TRUE(grid.rotation().isApprox(restored.rotation(),1e-12));
    EXPECT_TRUE(grid.translation().isApprox(restored.translation(),1e-12));
    EXPECT_THROW(restored.load(temp.path,"456"),std::runtime_error);
    auto other_box=c; other_box.body_box_min.x()=-.6;
    OccupancyGrid2D changed_box(other_box);
    EXPECT_THROW(changed_box.load(temp.path,"123"),std::runtime_error);
    other_box=c; other_box.body_box_enabled=false;
    OccupancyGrid2D disabled_box(other_box);
    EXPECT_THROW(disabled_box.load(temp.path,"123"),std::runtime_error);
    c.min_height=-.1; OccupancyGrid2D changed(c);
    EXPECT_THROW(changed.load(temp.path,"123"),std::runtime_error);
    std::ifstream in(OccupancyGrid2D::prefix(temp.path)+".pgm",std::ios::binary);
    std::string magic; int w,h,max; in>>magic>>w>>h>>max; in.get();
    const std::vector<unsigned char> pixels((std::istreambuf_iterator<char>(in)),{});
    ASSERT_EQ(pixels.size(),grid.occupancy().size());
    const auto data=grid.occupancy();
    for(int y=0;y<h;++y) for(int x=0;x<w;++x) {
        const int p=data[static_cast<std::size_t>(y)*w+x];
        EXPECT_EQ(pixels[static_cast<std::size_t>(h-1-y)*w+x],p<0?128:(p>=65?0:(p<=35?254:128)));
    }
    std::fstream corrupt(OccupancyGrid2D::prefix(temp.path)+".state",std::ios::in|std::ios::out|std::ios::binary);
    corrupt.seekp(-1,std::ios::end); corrupt.put('x'); corrupt.close();
    EXPECT_THROW(restored.load(temp.path,"123"),std::runtime_error);
}

TEST(OccupancyGrid2D, LegacyParentLoadsWithoutMovingGridAndSavesAsMap) {
    TempMap temp; Grid2DConfig c; OccupancyGrid2D grid(c);
    const Eigen::Matrix3d r=Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()).toRotationMatrix();
    OccupancyGrid2D::Cloud a,b;
    ASSERT_TRUE(grid.insert(points({{2.05,.01,0}}),r,{10,20,5},r*Eigen::Vector3d(0,0,-9.81),a,b));
    grid.save(temp.path,"123");
    const auto path=OccupancyGrid2D::prefix(temp.path)+".state";
    std::string cells;
    const auto read_header=[&]() {
        std::ifstream in(path,std::ios::binary);
        std::string magic; std::getline(in,magic);
        std::size_t length=0; in>>length; in.get();
        std::string text(length,'\0'); in.read(&text[0],length);
        cells.assign(std::istreambuf_iterator<char>(in),std::istreambuf_iterator<char>());
        return YAML::Load(text);
    };
    const auto write_header=[&](const YAML::Node &header) {
        YAML::Emitter out; out << header;
        std::ofstream stream(path,std::ios::binary);
        stream << "FLIO2D1\n" << out.size() << '\n';
        stream.write(out.c_str(),out.size());
        stream.write(cells.data(),cells.size());
    };
    auto header=read_header();
    EXPECT_EQ(header["parent_frame"].as<std::string>(),"map");
    header["parent_frame"]="camera_init"; write_header(header);
    OccupancyGrid2D restored(c);
    ASSERT_TRUE(restored.load(temp.path,"123"));
    EXPECT_EQ(grid.occupancy(),restored.occupancy());
    EXPECT_TRUE(grid.rotation().isApprox(restored.rotation(),1e-12));
    EXPECT_TRUE(grid.translation().isApprox(restored.translation(),1e-12));
    restored.save(temp.path,"123");
    header=read_header();
    EXPECT_EQ(header["parent_frame"].as<std::string>(),"map");
    header["parent_frame"]="odom"; write_header(header);
    EXPECT_THROW(restored.load(temp.path,"123"),std::runtime_error);
}

TEST(OccupancyGrid2D, MissingStateAndInvalidConfiguration) {
    OccupancyGrid2D grid{Grid2DConfig{}};
    EXPECT_FALSE(grid.load("/tmp/nonexistent_fastlio2d_map/old.pcd",""));
    Grid2DConfig c; c.resolution=0;
    EXPECT_THROW((OccupancyGrid2D(c)),std::runtime_error);
    c=Grid2DConfig{}; c.min_height=c.max_height;
    EXPECT_THROW((OccupancyGrid2D(c)),std::runtime_error);
    c=Grid2DConfig{}; c.body_box_min.x()=c.body_box_max.x();
    EXPECT_THROW((OccupancyGrid2D(c)),std::runtime_error);
    c=Grid2DConfig{}; c.body_box_max.z()=std::numeric_limits<double>::quiet_NaN();
    EXPECT_THROW((OccupancyGrid2D(c)),std::runtime_error);
}
