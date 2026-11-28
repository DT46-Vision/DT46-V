#ifndef RM_DETECTOR_YAW_REFINER_HPP
#define RM_DETECTOR_YAW_REFINER_HPP

#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <vector>

namespace DT46_VISION {

    // 单帧受限 yaw 精修参数
    struct RefineParams {
        bool enable = true;
        double armor_pitch_deg = 15.0;       // 装甲板相对地面的固定 pitch（统一 15°）
        double search_range_deg = 140.0;     // 搜索总跨度，以云台 yaw 为中心 ±range/2
        double search_step_deg = 1.0;
        double max_reproj_error_px = 30.0;   // 超过则 refine_valid=false
        Eigen::Vector3d rotation_rpy_deg{0.0, 0.0, -180.0};  // IMU 体轴补偿，须与 tracker 一致
        Eigen::Vector3d cam_fix_rpy_deg{-90.0, 0.0, -90.0};  // 光学系->body，对应 RmTF 的 cam_fix
    };

    struct RefineResult {
        bool valid = false;
        double yaw_refined_deg = 0.0;        // 与 pnp 现有 yaw 同约定（相机系，正对=0）
        double reproj_error = 0.0;           // 4 角点像素误差之和
        std::vector<cv::Point2f> reprojected_points;  // 调试用
    };

    class YawRefiner {
    public:
        explicit YawRefiner(const RefineParams& params = RefineParams());

        void setParams(const RefineParams& params) { params_ = params; }
        const RefineParams& params() const { return params_; }

        // 欧拉角(度, ZYX: Rz*Ry*Rx) -> 旋转矩阵，与 RmTF::euler_to_matrix("xyz") 一致
        static Eigen::Matrix3d eulerDegToMatrix(const Eigen::Vector3d& rpy_deg);

        // body -> world，含 rotation_rpy 补偿；yaw 原点任意，内部自洽即可
        Eigen::Matrix3d bodyToWorld(const Eigen::Vector3d& imu_rpy_deg) const;
        // 世界 -> 相机光心
        Eigen::Matrix3d worldToCamera(const Eigen::Vector3d& imu_rpy_deg) const;

        // 旋转矩阵的世界 yaw
        static double yawOf(const Eigen::Matrix3d& R);

        // DT46 本地系(x右, y下, z法线, 右手) 的 armor -> world
        static Eigen::Matrix3d armorToWorldDT46(double yaw_rad, double pitch_rad);

        RefineResult refine(
            const std::vector<cv::Point3f>& object_points,
            const std::vector<cv::Point2f>& image_points,
            const cv::Mat& camera_matrix,
            const cv::Mat& dist_coeffs,
            const cv::Vec3d& tvec,
            const Eigen::Vector3d& imu_rpy_deg) const;

    private:
        RefineParams params_;
    };

}

#endif  // RM_DETECTOR_YAW_REFINER_HPP
