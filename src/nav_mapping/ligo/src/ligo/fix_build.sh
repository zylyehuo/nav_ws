#!/bin/bash
# ROS2迁移持续修复脚本

set -e

echo "====== LIGO ROS2 迁移持续修复脚本 ======"
echo "当前时间: $(date)"
echo ""

# 设置环境
source ~/gnss_comm_ws/install/setup.bash
cd /home/wuyi/ligows

# 尝试编译
echo "开始编译..."
BUILD_LOG="/tmp/ligo_build_$(date +%s).log"
colcon build --packages-select ligo 2>&1 | tee "$BUILD_LOG"

# 分析错误
echo ""
echo "====== 编译结果分析 ======"

if grep -q "Finished.*ligo" "$BUILD_LOG"; then
    echo "✅ 编译成功！"
    exit 0
fi

echo "❌ 编译失败，分析错误类型..."
echo ""

# 统计错误类型
FATAL_ERRORS=$(grep -c "fatal error:" "$BUILD_LOG" || true)
COMPILE_ERRORS=$(grep -c " error:" "$BUILD_LOG" | grep -v "fatal" || true)
WARNINGS=$(grep -c "warning:" "$BUILD_LOG" || true)

echo "致命错误: $FATAL_ERRORS"
echo "编译错误: $COMPILE_ERRORS"
echo "警告: $WARNINGS"
echo ""

# 显示前10个错误
echo "====== 前10个关键错误 ======"
grep "fatal error:\|error:" "$BUILD_LOG" | head -10
echo ""

# 常见错误修复建议
echo "====== 修复建议 ======"

if grep -q "gnss_comm.*\.h.*No such file" "$BUILD_LOG"; then
    echo "1. gnss_comm头文件路径错误："
    echo "   需要将 .h 改为 msg/*.hpp"
    echo "   例如: GnssMeasMsg.h -> msg/gnss_meas_msg.hpp"
fi

if grep -q "invalid cast to abstract class" "$BUILD_LOG"; then
    echo "2. GTSAM Factor抽象类错误："
    echo "   这些factor类需要实现evaluateError()虚函数"
    echo "   检查include/gnss_factor/目录下的.hpp文件"
fi

if grep -q "\.seconds()" "$BUILD_LOG"; then
    echo "3. 时间API错误："
    echo "   需要用rclcpp::Time()包装: rclcpp::Time(stamp).seconds()"
fi

if grep -q "OdometryPtr" "$BUILD_LOG"; then
    echo "4. 智能指针类型错误："
    echo "   nav_msgs::OdometryPtr -> nav_msgs::msg::Odometry::SharedPtr"
fi

echo ""
echo "日志文件: $BUILD_LOG"
echo "请根据上述建议继续修复"
