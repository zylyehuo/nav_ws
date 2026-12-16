#include <nav_interfaces/msg/nav_stop.hpp>
#include <nav_interfaces/msg/nav_status.hpp>
#include <nav_interfaces/task_gate.hpp>
#include <nav_trajectory/reference_route.hpp>
#include <math.h>
#include <time.h>
#include <stdio.h>
#include <stdlib.h>
#include <fstream>
#include <iomanip>
#include <rclcpp/rclcpp.hpp>
#include <nav_interfaces/msg/nav_plan.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/polygon_stamped.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>

using namespace std;
std::shared_ptr<rclcpp::Node> node;
bool have_goal = false;
bool use_reference_path = false;
nav_trajectory::ReferenceRoute reference_route;
Eigen::Vector3d route_anchor = Eigen::Vector3d::Zero();
Eigen::Vector3d final_goal = Eigen::Vector3d::Zero();
std::string global_frame;
rclcpp::Publisher<nav_interfaces::msg::NavPlan>::SharedPtr plan_pub;
nav_interfaces::TaskGate task;
rclcpp::Publisher<nav_interfaces::msg::NavStatus>::SharedPtr state_pub;
void report(const std::string &s) {
  nav_interfaces::msg::NavStatus m;
  m.task_id = task.id();
  m.data = s;
  state_pub->publish(m);
}

const double PI = 3.1415926;

#define PLOTPATHSET 1

string pathFolder;
std::string debug_input_file;
unsigned long failed_query_count = 0;
double first_failed_query = -1.0;
double last_failed_query = -1.0;
double blocked_x = 0., blocked_y = 0.;
double solver_retry_seconds = 2.0;
double vehicleLength = 0.6;
double vehicleWidth = 0.6;
double sensorOffsetX = 0;
double sensorOffsetY = 0;
bool twoWayDrive = true;
double laserVoxelSize = 0.05;
double terrainVoxelSize = 0.2;
bool useTerrainAnalysis = false;
bool checkObstacle = true;
bool checkRotObstacle = false;
double adjacentRange = 3.5;
double obstacleHeightThre = 0.2;
double groundHeightThre = 0.1;
double costHeightThre = 0.1;
double costScore = 0.02;
bool useCost = false;
const int laserCloudStackNum = 1;
int laserCloudCount = 0;
int pointPerPathThre = 2;
double minRelZ = -0.5;
double maxRelZ = 0.25;
double maxSpeed = 1.0;
double dirWeight = 0.02;
double dirThre = 90.0;
bool dirToVehicle = false;
double pathScale = 1.0;
double minPathScale = 0.75;
double pathScaleStep = 0.25;
bool pathScaleBySpeed = true;
double minPathRange = 1.0;
double pathRangeStep = 0.5;
bool pathRangeBySpeed = true;
bool pathCropByGoal = true;
bool autonomyMode = false;
double autonomySpeed = 1.0;
double joyToSpeedDelay = 2.0;
double joyToCheckObstacleDelay = 5.0;
double goalClearRange = 0.5;
double goalX = 0;
double goalY = 0;

float joySpeed = 0;
float joySpeedRaw = 0;
float joyDir = 0;

const int pathNum = 343;
const int groupNum = 7;
float gridVoxelSize = 0.02;
float searchRadius = 0.45;
float gridVoxelOffsetX = 3.2;
float gridVoxelOffsetY = 4.5;
const int gridVoxelNumX = 161;
const int gridVoxelNumY = 451;
const int gridVoxelNum = gridVoxelNumX * gridVoxelNumY;

pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr terrainCloudDwz(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr laserCloudStack[laserCloudStackNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr plannerCloudCrop(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr boundaryCloud(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZI>::Ptr addedObstacles(new pcl::PointCloud<pcl::PointXYZI>());
pcl::PointCloud<pcl::PointXYZ>::Ptr startPaths[groupNum];
#if PLOTPATHSET == 1
pcl::PointCloud<pcl::PointXYZI>::Ptr paths[pathNum];
pcl::PointCloud<pcl::PointXYZI>::Ptr freePaths(new pcl::PointCloud<pcl::PointXYZI>());
#endif

int pathList[pathNum] = {0};
float endDirPathList[pathNum] = {0};
int clearPathList[36 * pathNum] = {0};
float pathPenaltyList[36 * pathNum] = {0};
float clearPathPerGroupScore[36 * groupNum] = {0};
std::vector<int> correspondences[gridVoxelNum];

bool newLaserCloud = false;
bool newTerrainCloud = false;

double odomTime = 0;
double joyTime = 0;

float vehicleRoll = 0, vehiclePitch = 0, vehicleYaw = 0;
float vehicleX = 0, vehicleY = 0, vehicleZ = 0;

pcl::VoxelGrid<pcl::PointXYZI> laserDwzFilter, terrainDwzFilter;

void odometryHandler(const nav_msgs::msg::Odometry::ConstSharedPtr &odom) {
  odomTime = rclcpp::Time(odom->header.stamp).seconds();

  double roll, pitch, yaw;
  geometry_msgs::msg::Quaternion geoQuat = odom->pose.pose.orientation;
  tf2::Matrix3x3(tf2::Quaternion(geoQuat.x, geoQuat.y, geoQuat.z, geoQuat.w))
      .getRPY(roll, pitch, yaw);

  vehicleRoll = roll;
  vehiclePitch = pitch;
  vehicleYaw = yaw;
  vehicleX = odom->pose.pose.position.x - cos(yaw) * sensorOffsetX + sin(yaw) * sensorOffsetY;
  vehicleY = odom->pose.pose.position.y - sin(yaw) * sensorOffsetX - cos(yaw) * sensorOffsetY;
  vehicleZ = odom->pose.pose.position.z;
}

void laserCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &laserCloud2) {
  if (!useTerrainAnalysis) {
    laserCloud->clear();
    pcl::fromROSMsg(*laserCloud2, *laserCloud);

    pcl::PointXYZI point;
    laserCloudCrop->clear();
    int laserCloudSize = laserCloud->points.size();
    for (int i = 0; i < laserCloudSize; i++) {
      point = laserCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) +
                       (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        laserCloudCrop->push_back(point);
      }
    }

    laserCloudDwz->clear();
    laserDwzFilter.setInputCloud(laserCloudCrop);
    laserDwzFilter.filter(*laserCloudDwz);

    newLaserCloud = true;
  }
}

void terrainCloudHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &terrainCloud2) {
  if (useTerrainAnalysis) {
    terrainCloud->clear();
    pcl::fromROSMsg(*terrainCloud2, *terrainCloud);

    pcl::PointXYZI point;
    terrainCloudCrop->clear();
    int terrainCloudSize = terrainCloud->points.size();
    for (int i = 0; i < terrainCloudSize; i++) {
      point = terrainCloud->points[i];

      float pointX = point.x;
      float pointY = point.y;
      float pointZ = point.z;

      float dis = sqrt((pointX - vehicleX) * (pointX - vehicleX) +
                       (pointY - vehicleY) * (pointY - vehicleY));
      if (dis < adjacentRange && (point.intensity > obstacleHeightThre || useCost)) {
        point.x = pointX;
        point.y = pointY;
        point.z = pointZ;
        terrainCloudCrop->push_back(point);
      }
    }

    terrainCloudDwz->clear();
    terrainDwzFilter.setInputCloud(terrainCloudCrop);
    terrainDwzFilter.filter(*terrainCloudDwz);

    newTerrainCloud = true;
  }
}

void joystickHandler(const sensor_msgs::msg::Joy::ConstSharedPtr &joy) {
  joyTime = node->now().seconds();

  joySpeedRaw = sqrt(joy->axes[3] * joy->axes[3] + joy->axes[4] * joy->axes[4]);
  joySpeed = joySpeedRaw;
  if (joySpeed > 1.0)
    joySpeed = 1.0;
  if (joy->axes[4] == 0)
    joySpeed = 0;

  if (joySpeed > 0) {
    joyDir = atan2(joy->axes[3], joy->axes[4]) * 180 / PI;
    if (joy->axes[4] < 0)
      joyDir *= -1;
  }

  if (joy->axes[4] < 0 && !twoWayDrive)
    joySpeed = 0;

  if (joy->axes[2] > -0.1) {
    autonomyMode = false;
  } else {
    autonomyMode = true;
  }

  if (joy->axes[5] > -0.1) {
    checkObstacle = true;
  } else {
    checkObstacle = false;
  }
}

void goalHandler(const geometry_msgs::msg::PointStamped::ConstSharedPtr &goal) {
  final_goal = Eigen::Vector3d(goal->point.x, goal->point.y, goal->point.z);
  goalX = goal->point.x;
  goalY = goal->point.y;
}

void speedHandler(const std_msgs::msg::Float32::ConstSharedPtr &speed) {
  double speedTime = node->now().seconds();

  if (autonomyMode && speedTime - joyTime > joyToSpeedDelay && joySpeedRaw == 0) {
    joySpeed = speed->data / maxSpeed;

    if (joySpeed < 0)
      joySpeed = 0;
    else if (joySpeed > 1.0)
      joySpeed = 1.0;
  }
}

void boundaryHandler(const geometry_msgs::msg::PolygonStamped::ConstSharedPtr &boundary) {
  boundaryCloud->clear();
  pcl::PointXYZI point, point1, point2;
  int boundarySize = boundary->polygon.points.size();

  if (boundarySize >= 1) {
    point2.x = boundary->polygon.points[0].x;
    point2.y = boundary->polygon.points[0].y;
    point2.z = boundary->polygon.points[0].z;
  }

  for (int i = 0; i < boundarySize; i++) {
    point1 = point2;

    point2.x = boundary->polygon.points[i].x;
    point2.y = boundary->polygon.points[i].y;
    point2.z = boundary->polygon.points[i].z;

    if (point1.z == point2.z) {
      float disX = point1.x - point2.x;
      float disY = point1.y - point2.y;
      float dis = sqrt(disX * disX + disY * disY);

      int pointNum = int(dis / terrainVoxelSize) + 1;
      for (int pointID = 0; pointID < pointNum; pointID++) {
        point.x = float(pointID) / float(pointNum) * point1.x +
                  (1.0 - float(pointID) / float(pointNum)) * point2.x;
        point.y = float(pointID) / float(pointNum) * point1.y +
                  (1.0 - float(pointID) / float(pointNum)) * point2.y;
        point.z = 0;
        point.intensity = 100.0;

        for (int j = 0; j < pointPerPathThre; j++) {
          boundaryCloud->push_back(point);
        }
      }
    }
  }
}

void addedObstaclesHandler(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &addedObstacles2) {
  addedObstacles->clear();
  pcl::fromROSMsg(*addedObstacles2, *addedObstacles);

  int addedObstaclesSize = addedObstacles->points.size();
  for (int i = 0; i < addedObstaclesSize; i++) {
    addedObstacles->points[i].intensity = 200.0;
  }
}

void checkObstacleHandler(const std_msgs::msg::Bool::ConstSharedPtr &checkObs) {
  double checkObsTime = node->now().seconds();

  if (autonomyMode && checkObsTime - joyTime > joyToCheckObstacleDelay) {
    checkObstacle = checkObs->data;
  }
}

int readPlyHeader(FILE *filePtr) {
  char str[50];
  int val, pointNum;
  string strCur, strLast;
  while (strCur != "end_header") {
    val = fscanf(filePtr, "%s", str);
    if (val != 1) {
      printf("\nError reading input files, exit.\n\n");
      exit(1);
    }

    strLast = strCur;
    strCur = string(str);

    if (strCur == "vertex" && strLast == "element") {
      val = fscanf(filePtr, "%d", &pointNum);
      if (val != 1) {
        printf("\nError reading input files, exit.\n\n");
        exit(1);
      }
    }
  }

  return pointNum;
}

void readStartPaths() {
  string fileName = pathFolder + "/startPaths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZ point;
  int val1, val2, val3, val4, groupID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1) {
      printf("\nError reading input files, exit.\n\n");
      exit(1);
    }

    if (groupID >= 0 && groupID < groupNum) {
      startPaths[groupID]->push_back(point);
    }
  }

  fclose(filePtr);
}

#if PLOTPATHSET == 1
void readPaths() {
  string fileName = pathFolder + "/paths.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int pointNum = readPlyHeader(filePtr);

  pcl::PointXYZI point;
  int pointSkipNum = 30;
  int pointSkipCount = 0;
  int val1, val2, val3, val4, val5, pathID;
  for (int i = 0; i < pointNum; i++) {
    val1 = fscanf(filePtr, "%f", &point.x);
    val2 = fscanf(filePtr, "%f", &point.y);
    val3 = fscanf(filePtr, "%f", &point.z);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%f", &point.intensity);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      printf("\nError reading input files, exit.\n\n");
      exit(1);
    }

    if (pathID >= 0 && pathID < pathNum) {
      pointSkipCount++;
      if (pointSkipCount > pointSkipNum) {
        paths[pathID]->push_back(point);
        pointSkipCount = 0;
      }
    }
  }

  fclose(filePtr);
}
#endif

void readPathList() {
  string fileName = pathFolder + "/pathList.ply";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  if (pathNum != readPlyHeader(filePtr)) {
    printf("\nIncorrect path number, exit.\n\n");
    exit(1);
  }

  int val1, val2, val3, val4, val5, pathID, groupID;
  float endX, endY, endZ;
  for (int i = 0; i < pathNum; i++) {
    val1 = fscanf(filePtr, "%f", &endX);
    val2 = fscanf(filePtr, "%f", &endY);
    val3 = fscanf(filePtr, "%f", &endZ);
    val4 = fscanf(filePtr, "%d", &pathID);
    val5 = fscanf(filePtr, "%d", &groupID);

    if (val1 != 1 || val2 != 1 || val3 != 1 || val4 != 1 || val5 != 1) {
      printf("\nError reading input files, exit.\n\n");
      exit(1);
    }

    if (pathID >= 0 && pathID < pathNum && groupID >= 0 && groupID < groupNum) {
      pathList[pathID] = groupID;
      endDirPathList[pathID] = 2.0 * atan2(endY, endX) * 180 / PI;
    }
  }

  fclose(filePtr);
}

void readCorrespondences() {
  string fileName = pathFolder + "/correspondences.txt";

  FILE *filePtr = fopen(fileName.c_str(), "r");
  if (filePtr == NULL) {
    printf("\nCannot read input files, exit.\n\n");
    exit(1);
  }

  int val1, gridVoxelID, pathID;
  for (int i = 0; i < gridVoxelNum; i++) {
    val1 = fscanf(filePtr, "%d", &gridVoxelID);
    if (val1 != 1) {
      printf("\nError reading input files, exit.\n\n");
      exit(1);
    }

    while (1) {
      val1 = fscanf(filePtr, "%d", &pathID);
      if (val1 != 1) {
        printf("\nError reading input files, exit.\n\n");
        exit(1);
      }

      if (pathID != -1) {
        if (gridVoxelID >= 0 && gridVoxelID < gridVoxelNum && pathID >= 0 && pathID < pathNum) {
          correspondences[gridVoxelID].push_back(pathID);
        }
      } else {
        break;
      }
    }
  }

  fclose(filePtr);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  node = std::make_shared<rclcpp::Node>("local_planner");

  pathFolder = node->declare_parameter("pathFolder", pathFolder);
  solver_retry_seconds = node->declare_parameter("solver_retry_seconds", 2.0);
  if (!std::isfinite(solver_retry_seconds) || solver_retry_seconds <= 0.0)
    throw std::invalid_argument("solver_retry_seconds must be finite and positive");
  debug_input_file = node->declare_parameter("debug_input_file", std::string{});
  vehicleLength = node->declare_parameter("vehicleLength", vehicleLength);
  vehicleWidth = node->declare_parameter("vehicleWidth", vehicleWidth);
  sensorOffsetX = node->declare_parameter("sensorOffsetX", sensorOffsetX);
  sensorOffsetY = node->declare_parameter("sensorOffsetY", sensorOffsetY);
  twoWayDrive = node->declare_parameter("twoWayDrive", twoWayDrive);
  laserVoxelSize = node->declare_parameter("laserVoxelSize", laserVoxelSize);
  terrainVoxelSize = node->declare_parameter("terrainVoxelSize", terrainVoxelSize);
  useTerrainAnalysis = node->declare_parameter("useTerrainAnalysis", useTerrainAnalysis);
  checkObstacle = node->declare_parameter("checkObstacle", checkObstacle);
  checkRotObstacle = node->declare_parameter("checkRotObstacle", checkRotObstacle);
  adjacentRange = node->declare_parameter("adjacentRange", adjacentRange);
  const double reference_lookahead = node->declare_parameter("reference_lookahead", adjacentRange);
  if (!std::isfinite(reference_lookahead) || reference_lookahead <= 0.)
    throw std::invalid_argument("reference_lookahead must be finite and positive");
  obstacleHeightThre = node->declare_parameter("obstacleHeightThre", obstacleHeightThre);
  groundHeightThre = node->declare_parameter("groundHeightThre", groundHeightThre);
  costHeightThre = node->declare_parameter("costHeightThre", costHeightThre);
  costScore = node->declare_parameter("costScore", costScore);
  useCost = node->declare_parameter("useCost", useCost);
  pointPerPathThre = node->declare_parameter("pointPerPathThre", pointPerPathThre);
  minRelZ = node->declare_parameter("minRelZ", minRelZ);
  maxRelZ = node->declare_parameter("maxRelZ", maxRelZ);
  maxSpeed = node->declare_parameter("maxSpeed", maxSpeed);
  dirWeight = node->declare_parameter("dirWeight", dirWeight);
  dirThre = node->declare_parameter("dirThre", dirThre);
  dirToVehicle = node->declare_parameter("dirToVehicle", dirToVehicle);
  pathScale = node->declare_parameter("pathScale", pathScale);
  minPathScale = node->declare_parameter("minPathScale", minPathScale);
  pathScaleStep = node->declare_parameter("pathScaleStep", pathScaleStep);
  pathScaleBySpeed = node->declare_parameter("pathScaleBySpeed", pathScaleBySpeed);
  minPathRange = node->declare_parameter("minPathRange", minPathRange);
  pathRangeStep = node->declare_parameter("pathRangeStep", pathRangeStep);
  pathRangeBySpeed = node->declare_parameter("pathRangeBySpeed", pathRangeBySpeed);
  pathCropByGoal = node->declare_parameter("pathCropByGoal", pathCropByGoal);
  autonomyMode = node->declare_parameter("autonomyMode", autonomyMode);
  autonomySpeed = node->declare_parameter("autonomySpeed", autonomySpeed);
  joyToSpeedDelay = node->declare_parameter("joyToSpeedDelay", joyToSpeedDelay);
  joyToCheckObstacleDelay =
      node->declare_parameter("joyToCheckObstacleDelay", joyToCheckObstacleDelay);
  goalClearRange = node->declare_parameter("goalClearRange", goalClearRange);
  goalX = node->declare_parameter("goalX", goalX);
  goalY = node->declare_parameter("goalY", goalY);

  auto subOdometry = node->create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(), odometryHandler);

  auto subLaserCloud = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "cloud", rclcpp::SensorDataQoS(), laserCloudHandler);

  auto subTerrainCloud = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "cmu/terrain_map", rclcpp::SensorDataQoS(), terrainCloudHandler);

  auto subJoystick = node->create_subscription<sensor_msgs::msg::Joy>(
      "/joy", rclcpp::SensorDataQoS(), joystickHandler);

  use_reference_path = node->declare_parameter("use_reference_path", false);
  auto subReference = node->create_subscription<nav_interfaces::msg::NavPlan>(
      "global_plan", 10, [](nav_interfaces::msg::NavPlan::ConstSharedPtr msg) {
        if (!use_reference_path) {
          if (msg->path.poses.size() != 1)
            return;
          if (!task.accept(msg->task_id))
            return;
          if (msg->path.header.frame_id != global_frame) {
            report("FAILED");
            return;
          }
          auto goal = std::make_shared<geometry_msgs::msg::PointStamped>();
          goal->header = msg->path.header;
          goal->point = msg->path.poses.front().pose.position;
          goalHandler(goal);
          first_failed_query = -1.0;
          have_goal = true;
          report("PLANNING");
          return;
        }
        if (msg->path.header.frame_id != global_frame)
          return;
        std::vector<Eigen::Vector3d> points;
        for (const auto &pose : msg->path.poses) {
          if (!pose.header.frame_id.empty() && pose.header.frame_id != global_frame)
            return;
          const auto &p = pose.pose.position;
          if (!std::isfinite(p.z))
            return;
          // Preserve route height for progress and completion at stacked
          // floors. The native primitive scorer still consumes only goal XY.
          points.emplace_back(p.x, p.y, p.z);
        }
        if (!task.accept(msg->task_id))
          return;
        if (!reference_route.assign(points))
          return;
        route_anchor = points.front();
        final_goal = reference_route.end();
        first_failed_query = -1.0;
        have_goal = true;
        report("PLANNING");
      });
  auto subStop = node->create_subscription<nav_interfaces::msg::NavStop>(
      "nav/stop", 10, [](nav_interfaces::msg::NavStop::SharedPtr m) {
        if (m->data && task.cancel(m->task_id))
          have_goal = false;
      });

  auto subSpeed = node->create_subscription<std_msgs::msg::Float32>(
      "/speed", rclcpp::SensorDataQoS(), speedHandler);

  auto subBoundary = node->create_subscription<geometry_msgs::msg::PolygonStamped>(
      "/navigation_boundary", rclcpp::SensorDataQoS(), boundaryHandler);

  auto subAddedObstacles = node->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/added_obstacles", rclcpp::SensorDataQoS(), addedObstaclesHandler);

  auto subCheckObstacle = node->create_subscription<std_msgs::msg::Bool>(
      "/check_obstacle", rclcpp::SensorDataQoS(), checkObstacleHandler);

  global_frame = node->declare_parameter("global_frame", std::string("map"));
  plan_pub = node->create_publisher<nav_interfaces::msg::NavPlan>("local_plan", 10);
  state_pub = node->create_publisher<nav_interfaces::msg::NavStatus>("nav/planner_state", 10);
  nav_msgs::msg::Path path;

#if PLOTPATHSET == 1
  auto pubFreePaths = node->create_publisher<sensor_msgs::msg::PointCloud2>("cmu/free_paths", 2);
#endif

  // auto pubLaserCloud=node->create_publisher<sensor_msgs::msg::PointCloud2>("/stacked_scans",2);

  printf("\nReading path files.\n");

  if (autonomyMode) {
    joySpeed = autonomySpeed / maxSpeed;

    if (joySpeed < 0)
      joySpeed = 0;
    else if (joySpeed > 1.0)
      joySpeed = 1.0;
  }

  for (int i = 0; i < laserCloudStackNum; i++) {
    laserCloudStack[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
  for (int i = 0; i < groupNum; i++) {
    startPaths[i].reset(new pcl::PointCloud<pcl::PointXYZ>());
  }
#if PLOTPATHSET == 1
  for (int i = 0; i < pathNum; i++) {
    paths[i].reset(new pcl::PointCloud<pcl::PointXYZI>());
  }
#endif
  for (int i = 0; i < gridVoxelNum; i++) {
    correspondences[i].resize(0);
  }

  laserDwzFilter.setLeafSize(laserVoxelSize, laserVoxelSize, laserVoxelSize);
  terrainDwzFilter.setLeafSize(terrainVoxelSize, terrainVoxelSize, terrainVoxelSize);

  readStartPaths();
#if PLOTPATHSET == 1
  readPaths();
#endif
  readPathList();
  readCorrespondences();

  printf("\nInitialization complete.\n\n");

  rclcpp::WallRate rate(100);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  bool status = rclcpp::ok();
  while (status) {
    executor.spin_some();
    if (!rclcpp::ok())
      break;
    if (!have_goal) {
      rate.sleep();
      continue;
    }
    if (node->now().seconds() - odomTime > 0.5) {
      report("BLOCKED");
      rate.sleep();
      continue;
    }
    if (use_reference_path) {
      // The native scorer sees only XY. Do not advance the 3-D cursor
      // along an upper return leg while driving beside or below a ramp.
      // Rejoin the last projection before spending more route distance.
      const Eigen::Vector3d position(vehicleX, vehicleY, vehicleZ);
      Eigen::Vector3d target = route_anchor;
      if ((position - route_anchor).norm() <= reference_lookahead) {
        route_anchor = reference_route.target(position, 0.);
        const double remaining = std::max(0., reference_lookahead - (position - route_anchor).norm());
        target = reference_route.target(route_anchor, remaining);
      }
      goalX = target.x();
      goalY = target.y();
    }
    // A complete reference route may revisit the same XY on another floor.
    // Do not report its completion from the native 2-D goal check alone.
    const double finish_distance =
        (Eigen::Vector3d(vehicleX, vehicleY, vehicleZ) - final_goal).norm();
    if (finish_distance < 0.15) {
      have_goal = false;
      report("TRAJECTORY_FINISHED");
      rate.sleep();
      continue;
    }

    if (newLaserCloud || newTerrainCloud) {
      if (newLaserCloud) {
        newLaserCloud = false;

        laserCloudStack[laserCloudCount]->clear();
        *laserCloudStack[laserCloudCount] = *laserCloudDwz;
        laserCloudCount = (laserCloudCount + 1) % laserCloudStackNum;

        plannerCloud->clear();
        for (int i = 0; i < laserCloudStackNum; i++) {
          *plannerCloud += *laserCloudStack[i];
        }
      }

      if (newTerrainCloud) {
        newTerrainCloud = false;

        plannerCloud->clear();
        *plannerCloud = *terrainCloudDwz;
      }

      float sinVehicleRoll = sin(vehicleRoll);
      float cosVehicleRoll = cos(vehicleRoll);
      float sinVehiclePitch = sin(vehiclePitch);
      float cosVehiclePitch = cos(vehiclePitch);
      float sinVehicleYaw = sin(vehicleYaw);
      float cosVehicleYaw = cos(vehicleYaw);

      pcl::PointXYZI point;
      plannerCloudCrop->clear();
      int plannerCloudSize = plannerCloud->points.size();
      for (int i = 0; i < plannerCloudSize; i++) {
        float pointX1 = plannerCloud->points[i].x - vehicleX;
        float pointY1 = plannerCloud->points[i].y - vehicleY;
        float pointZ1 = plannerCloud->points[i].z - vehicleZ;

        point.x = pointX1 * cosVehicleYaw + pointY1 * sinVehicleYaw;
        point.y = -pointX1 * sinVehicleYaw + pointY1 * cosVehicleYaw;
        point.z = pointZ1;
        point.intensity = plannerCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange &&
            ((point.z > minRelZ && point.z < maxRelZ) || useTerrainAnalysis)) {
          plannerCloudCrop->push_back(point);
        }
      }

      int boundaryCloudSize = boundaryCloud->points.size();
      for (int i = 0; i < boundaryCloudSize; i++) {
        point.x = ((boundaryCloud->points[i].x - vehicleX) * cosVehicleYaw +
                   (boundaryCloud->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(boundaryCloud->points[i].x - vehicleX) * sinVehicleYaw +
                   (boundaryCloud->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = boundaryCloud->points[i].z;
        point.intensity = boundaryCloud->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      int addedObstaclesSize = addedObstacles->points.size();
      for (int i = 0; i < addedObstaclesSize; i++) {
        point.x = ((addedObstacles->points[i].x - vehicleX) * cosVehicleYaw +
                   (addedObstacles->points[i].y - vehicleY) * sinVehicleYaw);
        point.y = (-(addedObstacles->points[i].x - vehicleX) * sinVehicleYaw +
                   (addedObstacles->points[i].y - vehicleY) * cosVehicleYaw);
        point.z = addedObstacles->points[i].z;
        point.intensity = addedObstacles->points[i].intensity;

        float dis = sqrt(point.x * point.x + point.y * point.y);
        if (dis < adjacentRange) {
          plannerCloudCrop->push_back(point);
        }
      }

      float pathRange = adjacentRange;
      if (pathRangeBySpeed)
        pathRange = adjacentRange * joySpeed;
      if (pathRange < minPathRange)
        pathRange = minPathRange;
      float relativeGoalDis = adjacentRange;

      if (autonomyMode) {
        float relativeGoalX =
            ((goalX - vehicleX) * cosVehicleYaw + (goalY - vehicleY) * sinVehicleYaw);
        float relativeGoalY =
            (-(goalX - vehicleX) * sinVehicleYaw + (goalY - vehicleY) * cosVehicleYaw);

        relativeGoalDis = sqrt(relativeGoalX * relativeGoalX + relativeGoalY * relativeGoalY);
        joyDir = atan2(relativeGoalY, relativeGoalX) * 180 / PI;

        if (!twoWayDrive) {
          if (joyDir > 90.0)
            joyDir = 90.0;
          else if (joyDir < -90.0)
            joyDir = -90.0;
        }
      }

      bool pathFound = false;
      float defPathScale = pathScale;
      const auto saveScorerInput = [&](const std::string &filename) {
        std::ofstream snapshot(filename);
        snapshot << std::setprecision(17) << odomTime << ' ' << vehicleX << ' ' << vehicleY << ' '
                 << vehicleZ << ' ' << vehicleYaw << ' ' << goalX << ' ' << goalY << '\n'
                 << joySpeed << ' ' << joyDir << ' ' << relativeGoalDis << ' ' << defPathScale
                 << '\n'
                 << plannerCloudCrop->size() << '\n';
        for (const auto &sample : plannerCloudCrop->points)
          snapshot << sample.x << ' ' << sample.y << ' ' << sample.z << ' ' << sample.intensity
                   << '\n';
      };

      if (pathScaleBySpeed)
        pathScale = defPathScale * joySpeed;
      if (pathScale < minPathScale)
        pathScale = minPathScale;

      while (pathScale >= minPathScale && pathRange >= minPathRange) {
        for (int i = 0; i < 36 * pathNum; i++) {
          clearPathList[i] = 0;
          pathPenaltyList[i] = 0;
        }
        for (int i = 0; i < 36 * groupNum; i++) {
          clearPathPerGroupScore[i] = 0;
        }

        float minObsAngCW = -180.0;
        float minObsAngCCW = 180.0;
        float diameter = sqrt(vehicleLength / 2.0 * vehicleLength / 2.0 +
                              vehicleWidth / 2.0 * vehicleWidth / 2.0);
        float angOffset = atan2(vehicleWidth, vehicleLength) * 180.0 / PI;
        int plannerCloudCropSize = plannerCloudCrop->points.size();
        for (int i = 0; i < plannerCloudCropSize; i++) {
          float x = plannerCloudCrop->points[i].x / pathScale;
          float y = plannerCloudCrop->points[i].y / pathScale;
          float h = plannerCloudCrop->points[i].intensity;
          float dis = sqrt(x * x + y * y);

          if (dis < pathRange / pathScale &&
              (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal) &&
              checkObstacle) {
            for (int rotDir = 0; rotDir < 36; rotDir++) {
              float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
              float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
              if (angDiff > 180.0) {
                angDiff = 360.0 - angDiff;
              }
              if ((angDiff > dirThre && !dirToVehicle) ||
                  (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
                  ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) &&
                   fabs(joyDir) > 90.0 && dirToVehicle)) {
                continue;
              }

              float x2 = cos(rotAng) * x + sin(rotAng) * y;
              float y2 = -sin(rotAng) * x + cos(rotAng) * y;

              float scaleY = x2 / gridVoxelOffsetX + searchRadius / gridVoxelOffsetY *
                                                         (gridVoxelOffsetX - x2) / gridVoxelOffsetX;

              int indX = int((gridVoxelOffsetX + gridVoxelSize / 2 - x2) / gridVoxelSize);
              int indY = int((gridVoxelOffsetY + gridVoxelSize / 2 - y2 / scaleY) / gridVoxelSize);
              if (indX >= 0 && indX < gridVoxelNumX && indY >= 0 && indY < gridVoxelNumY) {
                int ind = gridVoxelNumY * indX + indY;
                int blockedPathByVoxelNum = correspondences[ind].size();
                for (int j = 0; j < blockedPathByVoxelNum; j++) {
                  if (h > obstacleHeightThre || !useTerrainAnalysis) {
                    clearPathList[pathNum * rotDir + correspondences[ind][j]]++;
                  } else {
                    if (pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] < h &&
                        h > groundHeightThre) {
                      pathPenaltyList[pathNum * rotDir + correspondences[ind][j]] = h;
                    }
                  }
                }
              }
            }
          }

          if (dis < diameter / pathScale &&
              (fabs(x) > vehicleLength / pathScale / 2.0 ||
               fabs(y) > vehicleWidth / pathScale / 2.0) &&
              (h > obstacleHeightThre || !useTerrainAnalysis) && checkRotObstacle) {
            float angObs = atan2(y, x) * 180.0 / PI;
            if (angObs > 0) {
              if (minObsAngCCW > angObs - angOffset)
                minObsAngCCW = angObs - angOffset;
              if (minObsAngCW < angObs + angOffset - 180.0)
                minObsAngCW = angObs + angOffset - 180.0;
            } else {
              if (minObsAngCW < angObs + angOffset)
                minObsAngCW = angObs + angOffset;
              if (minObsAngCCW > 180.0 + angObs - angOffset)
                minObsAngCCW = 180.0 + angObs - angOffset;
            }
          }
        }

        if (minObsAngCW > 0)
          minObsAngCW = 0;
        if (minObsAngCCW < 0)
          minObsAngCCW = 0;

        for (int i = 0; i < 36 * pathNum; i++) {
          int rotDir = int(i / pathNum);
          float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
          if (angDiff > 180.0) {
            angDiff = 360.0 - angDiff;
          }
          if ((angDiff > dirThre && !dirToVehicle) ||
              (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
              ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) &&
               fabs(joyDir) > 90.0 && dirToVehicle)) {
            continue;
          }

          if (clearPathList[i] < pointPerPathThre) {
            float penaltyScore = 1.0 - pathPenaltyList[i] / costHeightThre;
            if (penaltyScore < costScore)
              penaltyScore = costScore;

            float dirDiff = fabs(joyDir - endDirPathList[i % pathNum] - (10.0 * rotDir - 180.0));
            if (dirDiff > 360.0) {
              dirDiff -= 360.0;
            }
            if (dirDiff > 180.0) {
              dirDiff = 360.0 - dirDiff;
            }

            float rotDirW;
            if (rotDir < 18)
              rotDirW = fabs(fabs(rotDir - 9) + 1);
            else
              rotDirW = fabs(fabs(rotDir - 27) + 1);
            float score = (1 - sqrt(sqrt(dirWeight * dirDiff))) * rotDirW * rotDirW * rotDirW *
                          rotDirW * penaltyScore;
            if (score > 0) {
              clearPathPerGroupScore[groupNum * rotDir + pathList[i % pathNum]] += score;
            }
          }
        }

        float maxScore = 0;
        int selectedGroupID = -1;
        for (int i = 0; i < 36 * groupNum; i++) {
          int rotDir = int(i / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
          float rotDeg = 10.0 * rotDir;
          if (rotDeg > 180.0)
            rotDeg -= 360.0;
          if (maxScore < clearPathPerGroupScore[i] &&
              ((rotAng * 180.0 / PI > minObsAngCW && rotAng * 180.0 / PI < minObsAngCCW) ||
               (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) ||
               !checkRotObstacle)) {
            maxScore = clearPathPerGroupScore[i];
            selectedGroupID = i;
          }
        }

        if (selectedGroupID >= 0) {
          // A 2-D primitive can finish under a goal on another level.
          // Keep the native result distinct from an exhausted search.
          const bool wrong_level = relativeGoalDis < 0.15 &&
              std::abs(final_goal.z() - vehicleZ) >= 0.15 &&
              std::hypot(final_goal.x() - vehicleX, final_goal.y() - vehicleY) < 0.15;
          if (!debug_input_file.empty()) {
            static unsigned long successes = 0;
            static auto recorded_task = decltype(task.id()){};
            ++successes;
            if (wrong_level || task.id() != recorded_task || (successes & (successes - 1)) == 0) {
              recorded_task = task.id();
              const auto file = debug_input_file + ".success." + std::to_string(successes);
              saveScorerInput(file);
              RCLCPP_INFO(node->get_logger(), "Native selection %d, input %s", selectedGroupID, file.c_str());
            }
          }
          int rotDir = int(selectedGroupID / groupNum);
          float rotAng = (10.0 * rotDir - 180.0) * PI / 180;

          selectedGroupID = selectedGroupID % groupNum;
          int selectedPathLength = startPaths[selectedGroupID]->points.size();
          path.poses.resize(selectedPathLength);
          for (int i = 0; i < selectedPathLength; i++) {
            float x = startPaths[selectedGroupID]->points[i].x;
            float y = startPaths[selectedGroupID]->points[i].y;
            float z = startPaths[selectedGroupID]->points[i].z;
            float dis = sqrt(x * x + y * y);

            if (dis <= pathRange / pathScale && dis <= relativeGoalDis / pathScale) {
              path.poses[i].pose.position.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
              path.poses[i].pose.position.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
              path.poses[i].pose.position.z = pathScale * z;
            } else {
              path.poses.resize(i);
              break;
            }
          }

          path.header.stamp = rclcpp::Time(static_cast<int64_t>(odomTime * 1e9));
          path.header.frame_id = "vehicle";
          if (wrong_level || path.poses.size() < 2) {
            have_goal = false;
            report(wrong_level ? "FAILED: planar endpoint on another level"
                               : "FAILED: selected primitive has no executable segment");
          } else {
            nav_interfaces::msg::NavPlan result;
            result.task_id = task.id();
            result.representation = result.PATH;
            result.path = path;
            result.path.header.frame_id = global_frame;
            result.path.header.stamp = node->now();
            for (auto &pose : result.path.poses) {
              double x = pose.pose.position.x, y = pose.pose.position.y;
              pose.header = result.path.header;
              pose.pose.position.x = vehicleX + cos(vehicleYaw) * x - sin(vehicleYaw) * y;
              pose.pose.position.y = vehicleY + sin(vehicleYaw) * x + cos(vehicleYaw) * y;
              pose.pose.position.z += vehicleZ;
              pose.pose.orientation.w = 1;
            }
            plan_pub->publish(result);
            report("ACTIVE");
          }

#if PLOTPATHSET == 1
          freePaths->clear();
          for (int i = 0; i < 36 * pathNum; i++) {
            int rotDir = int(i / pathNum);
            float rotAng = (10.0 * rotDir - 180.0) * PI / 180;
            float rotDeg = 10.0 * rotDir;
            if (rotDeg > 180.0)
              rotDeg -= 360.0;
            float angDiff = fabs(joyDir - (10.0 * rotDir - 180.0));
            if (angDiff > 180.0) {
              angDiff = 360.0 - angDiff;
            }
            if ((angDiff > dirThre && !dirToVehicle) ||
                (fabs(10.0 * rotDir - 180.0) > dirThre && fabs(joyDir) <= 90.0 && dirToVehicle) ||
                ((10.0 * rotDir > dirThre && 360.0 - 10.0 * rotDir > dirThre) &&
                 fabs(joyDir) > 90.0 && dirToVehicle) ||
                !((rotAng * 180.0 / PI > minObsAngCW && rotAng * 180.0 / PI < minObsAngCCW) ||
                  (rotDeg > minObsAngCW && rotDeg < minObsAngCCW && twoWayDrive) ||
                  !checkRotObstacle)) {
              continue;
            }

            if (clearPathList[i] < pointPerPathThre) {
              int freePathLength = paths[i % pathNum]->points.size();
              for (int j = 0; j < freePathLength; j++) {
                point = paths[i % pathNum]->points[j];

                float x = point.x;
                float y = point.y;
                float z = point.z;

                float dis = sqrt(x * x + y * y);
                if (dis <= pathRange / pathScale &&
                    (dis <= (relativeGoalDis + goalClearRange) / pathScale || !pathCropByGoal)) {
                  point.x = pathScale * (cos(rotAng) * x - sin(rotAng) * y);
                  point.y = pathScale * (sin(rotAng) * x + cos(rotAng) * y);
                  point.z = pathScale * z;
                  point.intensity = 1.0;

                  freePaths->push_back(point);
                }
              }
            }
          }

          sensor_msgs::msg::PointCloud2 freePaths2;
          pcl::toROSMsg(*freePaths, freePaths2);
          freePaths2.header.stamp = rclcpp::Time(static_cast<int64_t>(odomTime * 1e9));
          freePaths2.header.frame_id = "vehicle";
          pubFreePaths->publish(freePaths2);
#endif
        }

        if (selectedGroupID < 0) {
          if (pathScale >= minPathScale + pathScaleStep) {
            pathScale -= pathScaleStep;
            pathRange = adjacentRange * pathScale / defPathScale;
          } else {
            pathRange -= pathRangeStep;
          }
        } else {
          pathFound = true;
          break;
        }
      }
      pathScale = defPathScale;

      // Short, intermittent selections can leave the robot oscillating
      // at one obstacle. End that retry window on progress, a clock
      // reset, or half a second without another failed observation.
      if (odomTime < last_failed_query || odomTime - last_failed_query > 0.5 ||
          (pathFound && std::hypot(vehicleX - blocked_x, vehicleY - blocked_y) >=
                            0.5 * vehicleLength))
        first_failed_query = -1.0;
      if (!pathFound) {
        last_failed_query = odomTime;
        if (first_failed_query < 0.0) {
          first_failed_query = odomTime;
          blocked_x = vehicleX;
          blocked_y = vehicleY;
        }
        const bool exhausted = odomTime-first_failed_query >= solver_retry_seconds;
        // Optional exact scorer input for upstream replay. Logarithmic capture
        // bounds I/O during a persistent failure; disabled in normal operation.
        ++failed_query_count;
        if (!debug_input_file.empty() && (exhausted || (failed_query_count & (failed_query_count - 1)) == 0)) {
          saveScorerInput(debug_input_file + "." + std::to_string(failed_query_count));
          RCLCPP_WARN(node->get_logger(), "No native primitive selected; replay input %s.%lu",
                      debug_input_file.c_str(), failed_query_count);
        }
        if (exhausted) {
          have_goal = false;
          report("FAILED: no native primitive available after repeated observations");
        } else {
          report("BLOCKED");
        }

#if PLOTPATHSET == 1
        freePaths->clear();
        sensor_msgs::msg::PointCloud2 freePaths2;
        pcl::toROSMsg(*freePaths, freePaths2);
        freePaths2.header.stamp = rclcpp::Time(static_cast<int64_t>(odomTime * 1e9));
        freePaths2.header.frame_id = "vehicle";
        pubFreePaths->publish(freePaths2);
#endif
      }

      /*sensor_msgs::msg::PointCloud2 plannerCloud2;
      pcl::toROSMsg(*plannerCloudCrop, plannerCloud2);
      plannerCloud2.header.stamp = rclcpp::Time(static_cast<int64_t>(odomTime*1e9));
      plannerCloud2.header.frame_id = "vehicle";
      pubLaserCloud->publish(plannerCloud2);*/
    }

    status = rclcpp::ok();
    rate.sleep();
  }

  return 0;
}
