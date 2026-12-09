# Team Development Guide for gnss_comm (ROS2)

This guide helps team members get started with the gnss_comm package in a standardized ROS2 environment.

## Quick Start for Team Members

### Option 1: Using Docker (Recommended for Consistency)

Docker ensures everyone uses the same environment, eliminating "works on my machine" issues.

#### First Time Setup
```bash
# 1. Clone the repository
git clone https://github.com/HKUST-Aerial-Robotics/gnss_comm.git
cd gnss_comm/docker

# 2. Build the Docker image (this takes a few minutes)
make build

# 3. Start the development container
make up

# 4. Enter the container
make shell
```

#### Daily Development Workflow
```bash
# Start your day
cd gnss_comm/docker
make up          # Start container
make shell       # Enter container

# Inside the container
cd /root/colcon_ws
colcon build --packages-select gnss_comm

# Test your changes
source install/setup.bash
# ... run your tests or applications ...

# End of day
exit             # Exit container shell
make down        # Stop container
```

### Option 2: Local Installation

If you prefer local development:

```bash
# 1. Install ROS2 Humble
# Follow: https://docs.ros.org/en/humble/Installation.html

# 2. Install dependencies
sudo apt-get install libgoogle-glog-dev

# 3. Install Eigen 3.3.3 (see README.md section 1.3)

# 4. Setup workspace
mkdir -p ~/colcon_ws/src
cd ~/colcon_ws/src
git clone https://github.com/HKUST-Aerial-Robotics/gnss_comm.git

# 5. Build
cd ~/colcon_ws
colcon build --packages-select gnss_comm
source install/setup.bash
```

## Important Notes for Team

### ROS2 Message Field Changes
When using this package, be aware that some message fields have been renamed for ROS2 compliance:

**GnssEphemMsg:**
- `A` → `a`
- `OMG0` → `omg0`
- `M0` → `m0`
- `OMG_dot` → `omg_dot`
- `A_dot` → `a_dot`

**GnssObsMsg:**
- `CN0` → `cn0`
- `LLI` → `lli`

**Example:**
```cpp
// ROS1 (old)
double semi_major_axis = ephem_msg.A;

// ROS2 (new)
double semi_major_axis = ephem_msg.a;
```

### Build Commands Cheat Sheet

| Task | Command |
|------|---------|
| Build package | `colcon build --packages-select gnss_comm` |
| Build with verbose | `colcon build --packages-select gnss_comm --event-handlers console_direct+` |
| Clean build | `rm -rf build install log && colcon build` |
| Source workspace | `source install/setup.bash` |

### Common Issues

#### Issue: "package 'gnss_comm' not found"
**Solution:** Make sure you sourced the workspace:
```bash
source install/setup.bash
```

#### Issue: Docker permission denied
**Solution:**
```bash
sudo usermod -aG docker $USER
# Then logout and login again
```

#### Issue: Build fails with "gnss_comm_lib not found"
**Solution:** The library is named `gnss_comm_lib` in ROS2. This is expected and handled automatically.

## Git Workflow

```bash
# 1. Create feature branch
git checkout -b feature/your-feature-name

# 2. Make changes and test
colcon build --packages-select gnss_comm
# ... test your changes ...

# 3. Commit
git add .
git commit -m "Description of changes"

# 4. Push and create PR
git push origin feature/your-feature-name
```

## Testing

Always test your changes before committing:

```bash
# Build
colcon build --packages-select gnss_comm

# Source
source install/setup.bash

# Run your tests
# (Add specific test commands as needed)
```

## Getting Help

- Check the [README.md](../README.md) for detailed setup instructions
- Review the [CLAUDE.md](../../CLAUDE.md) for architecture overview
- Ask team members in the project channel

## Resources

- [ROS2 Humble Documentation](https://docs.ros.org/en/humble/)
- [Colcon Documentation](https://colcon.readthedocs.io/)
- [Docker Documentation](https://docs.docker.com/)
- [RTKLIB Documentation](http://www.rtklib.com/prog/manual_2.4.2.pdf)
