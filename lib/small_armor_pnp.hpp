#pragma once

#include <array>

#include <opencv2/core.hpp>

// 小装甲板的四个观测点按“左灯条中心、右灯条中心”的矩形顺序传入：
// 左灯条上端/下端、右灯条上端/下端。函数内部会转换成现有 PnP 物点顺序。
//
// 坐标约定：
// - 相机坐标系：x 向右，y 向下，z 沿光轴向前，单位为米。
// - 装甲板坐标系：x 为板面法线，y 指向图中左侧，z 沿灯条向上。
// - R：装甲板坐标系 -> 相机坐标系；tvec：装甲板原点在相机坐标系中的位置。

struct SmallArmorModel
{
    // 左右灯条中心线之间的物理距离。
    double lightCenterDistanceMeters = 0.135;
    // 检测到的灯条 top/bottom 两个端点之间的物理长度。
    double lightLengthMeters = 0.055;
};

struct SmallArmorPoseSolution
{
    bool valid = false;
    cv::Vec3d rvec = {0.0, 0.0, 0.0};
    cv::Vec3d tvec = {0.0, 0.0, 0.0};
    cv::Matx33d R_camera_from_armor = cv::Matx33d::eye();
    double reprojectionRmsePx = 1e9;
    double reprojectionMaxPx = 1e9;

    // 装甲板法线朝向。仅用于分析 PnP 解，不是协议 yaw 控制误差。
    double armorNormalYawDeg = 0.0;
};

struct SmallArmorPnPResult
{
    std::array<SmallArmorPoseSolution, 2> solutions{};
    int solutionCount = 0;

    // 只按重投影误差得到的首选解，不包含时序连续性信息。
    int preferredIndex = -1;

    // 时序选择器最终选中的解。尚未选择前为 -1。
    int selectedIndex = -1;

    // 两组解的重投影误差接近但姿态相差明显，说明当前位姿存在歧义。
    // 即使已按上一帧选出较连续的解，也不应把这个标记误认为高置信度。
    bool ambiguous = false;
    double solutionErrorGapPx = 0.0;
    double solutionRotationGapDeg = 0.0;

    const SmallArmorPoseSolution* activeSolution() const
    {
        const int index = (selectedIndex >= 0) ? selectedIndex : preferredIndex;
        if (index < 0 || index >= solutionCount)
            return nullptr;
        return &solutions[static_cast<std::size_t>(index)];
    }
};

// 使用小装甲板固定模型（灯条中心距 135 mm、灯条中心上下间距 55 mm）
// 调用 GENERIC IPPE，保留最多两组正深度解，并分别计算重投影误差。
SmallArmorPnPResult solveSmallArmorPnP(
    const std::array<cv::Point2d, 4>& observedPoints,
    const cv::Mat& cameraMatrix,
    const cv::Mat& distortionCoefficients,
    const SmallArmorModel& model = {});

// 对连续帧的同一目标比较两组 IPPE 解。两组解重投影误差接近时，优先选择
// 与上一帧旋转、平移更连续的一组，避免近正面时在两组镜像姿态之间来回跳。
class SmallArmorPoseSelector
{
public:
    int select(SmallArmorPnPResult& result) const;
    void accept(const SmallArmorPnPResult& result, int solutionIndex);
    void markTargetMissing();
    void reset();

    bool hasPreviousPose() const { return hasPreviousPose_; }

private:
    bool hasPreviousPose_ = false;
    cv::Matx33d previousR_ = cv::Matx33d::eye();
    cv::Vec3d previousT_ = {0.0, 0.0, 0.0};
    int consecutiveMissingFrames_ = 0;
};

double rotationDistanceDeg(const cv::Matx33d& a, const cv::Matx33d& b);
