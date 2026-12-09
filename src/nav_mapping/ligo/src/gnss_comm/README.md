# gnss_comm

**Authors/Maintainers:** CAO Shaozu (shaozu.cao AT gmail.com)

The *gnss_comm* package contains basic definitions and utility functions for GNSS raw measurement processing.

**Note:** This package has been migrated from ROS1 to ROS2 Humble. For the original ROS1 version, please refer to earlier releases.

## 1. Prerequisites

### 1.1 C++14 Compiler
This package requires C++14 standard support.

### 1.2 ROS2
This package is developed for [ROS2 Humble](https://docs.ros.org/en/humble/index.html). Other ROS2 distributions may also work but have not been tested.

### 1.3 Eigen
Our code uses [Eigen 3.3.3](https://gitlab.com/libeigen/eigen/-/archive/3.3.3/eigen-3.3.3.zip) for matrix manipulation. After downloading and unzipping the Eigen source code package, you may install it with the following commands:

```bash
cd eigen-3.3.3/
mkdir build
cd build
cmake ..
sudo make install
```

### 1.4 Glog
We use google's glog library for message output. If you are using Ubuntu, install it by:
```bash
sudo apt-get install libgoogle-glog-dev
```
If you are on other OS or just want to build it from source, please follow [these instructions](https://github.com/google/glog#building-glog-with-cmake) to install it.


## 2. Build gnss_comm library
Clone the repository to your colcon workspace (for example `~/colcon_ws/`):
```bash
cd ~/colcon_ws/src/
git clone https://github.com/HKUST-Aerial-Robotics/gnss_comm.git
```
Then build the package with:
```bash
cd ~/colcon_ws/
colcon build --packages-select gnss_comm
source install/setup.bash
```
If you encounter any problem during the building of *gnss_comm*, try with docker in [the next section](#docker_section).

## 3. <a name="docker_section"></a>Docker Support
To simplify the building process and ensure consistent environments across the team, we provide Docker support. Docker isolates the code from your local environment, ensuring reproducible builds.

### 3.1 Prerequisites
- [Docker](https://docs.docker.com/get-docker/) installed on your machine
- [Docker Compose](https://docs.docker.com/compose/install/) (optional, for easier management)
- Add your account to `docker` group: `sudo usermod -aG docker $USER`
  - **Relaunch the terminal or logout and re-login if you get `Permission denied` error**

### 3.2 Build Docker Image
```bash
cd ~/colcon_ws/src/gnss_comm/docker
make build
```
The docker image `gnss_comm:latest` should be successfully built after a while. You can check all available docker images by:
```bash
docker image ls
```

### 3.3 Run Docker Container

#### Option 1: Quick Run (one-time container)
```bash
make run
# Or directly:
docker run -it --rm gnss_comm:latest
```

#### Option 2: Development Container (recommended for team development)
Using docker-compose for persistent development environment:
```bash
# Start the container in background
make up

# Enter the container shell
make shell

# Inside the container, the workspace is at /root/colcon_ws
# The code is already built and sourced

# To rebuild after code changes:
cd /root/colcon_ws
colcon build --packages-select gnss_comm

# Stop the container when done
make down
```

### 3.4 Docker Commands Reference
Run `make` or `make help` in the `docker/` directory to see all available commands:
- `make build` - Build docker image
- `make run` - Run container interactively (one-time)
- `make up` - Start container in background (persistent)
- `make shell` - Open shell in running container
- `make down` - Stop and remove container
- `make clean` - Remove docker image

## 4. ROS2 Migration Notes

Key differences from the original ROS1 version:

### 4.1 Message Field Naming
ROS2 enforces strict field naming conventions (lowercase with underscores). The following fields were renamed:
- **GnssEphemMsg**: `A` → `a`, `OMG0` → `omg0`, `M0` → `m0`, `OMG_dot` → `omg_dot`, `A_dot` → `a_dot`
- **GnssObsMsg**: `CN0` → `cn0`, `LLI` → `lli`

### 4.2 Build System
- Uses `colcon` instead of `catkin_make`
- Build with: `colcon build --packages-select gnss_comm`
- Source with: `source install/setup.bash` (not `devel/setup.bash`)

### 4.3 Library Name
The compiled library is named `gnss_comm_lib` to avoid conflicts with rosidl-generated message targets.

## 5. Acknowledgements
Many of the definitions and utility functions in this package are adapted from [RTKLIB](http://www.rtklib.com/).

## 6. License
The source code is released under [GPLv3](https://www.gnu.org/licenses/gpl-3.0.html) license.
