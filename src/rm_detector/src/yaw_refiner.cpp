#include "rm_detector/yaw_refiner.hpp"

#include <opencv2/core/eigen.hpp>

#include <cmath>
#include <limits>

namespace DT46_VISION {

    namespace {
        constexpr double kDeg2Rad = M_PI / 180.0;
        constexpr double kRad2Deg = 180.0 / M_PI;

        double wrapRad(double angle) {
            while (angle > M_PI) angle -= 2.0 * M_PI;
            while (angle <= -M_PI) angle += 2.0 * M_PI;
            return angle;
        }
    }

    YawRefiner::YawRefiner(const RefineParams& params) : params_(params) {}

    Eigen::Matrix3d YawRefiner::eulerDegToMatrix(const Eigen::Vector3d& rpy_deg) {
        const double roll = rpy_deg(0) * kDeg2Rad;
        const double pitch = rpy_deg(1) * kDeg2Rad;
        const double yaw = rpy_deg(2) * kDeg2Rad;
        const Eigen::AngleAxisd rz(yaw, Eigen::Vector3d::UnitZ());
        const Eigen::AngleAxisd ry(pitch, Eigen::Vector3d::UnitY());
        const Eigen::AngleAxisd rx(roll, Eigen::Vector3d::UnitX());
        return (rz * ry * rx).toRotationMatrix();
    }

    Eigen::Matrix3d YawRefiner::bodyToWorld(const Eigen::Vector3d& imu_rpy_deg) const {
        // 与 RmTF::rotate_pose_axis 的 R_final = R_current * R_fix 对齐
        return eulerDegToMatrix(imu_rpy_deg) * eulerDegToMatrix(params_.rotation_rpy_deg);
    }

    Eigen::Matrix3d YawRefiner::worldToCamera(const Eigen::Vector3d& imu_rpy_deg) const {
        // R_cam2world = R_body2world * R_cam2body；世界->相机取转置
        const Eigen::Matrix3d R_body2world = bodyToWorld(imu_rpy_deg);
        const Eigen::Matrix3d R_cam2body = eulerDegToMatrix(params_.cam_fix_rpy_deg);
        return (R_body2world * R_cam2body).transpose();
    }

    double YawRefiner::yawOf(const Eigen::Matrix3d& R) {
        return std::atan2(R(1, 0), R(0, 0));
    }

    Eigen::Matrix3d YawRefiner::armorToWorldDT46(double yaw_rad, double pitch_rad) {
        const double sy = std::sin(yaw_rad);
        const double cy = std::cos(yaw_rad);
        const double sp = std::sin(pitch_rad);
        const double cp = std::cos(pitch_rad);
        // 列 = 本地 X(右) / Y(下) / Z(法线) 在世界系的方向
        Eigen::Matrix3d R;
        R <<  sy, -cy * sp,  cy * cp,
             -cy, -sy * sp,  sy * cp,
              0.0,     -cp,       -sp;
        return R;
    }

    RefineResult YawRefiner::refine(
        const std::vector<cv::Point3f>& object_points,
        const std::vector<cv::Point2f>& image_points,
        const cv::Mat& camera_matrix,
        const cv::Mat& dist_coeffs,
        const cv::Vec3d& tvec,
        const Eigen::Vector3d& imu_rpy_deg) const {

        RefineResult out;
        if (!params_.enable) return out;
        if (object_points.size() != 4 || image_points.size() != 4) return out;
        if (camera_matrix.empty()) return out;
        if (!std::isfinite(tvec[0]) || !std::isfinite(tvec[1]) || !std::isfinite(tvec[2])) return out;
        if (tvec[2] <= 1e-6) return out;

        const double step_deg = std::max(0.1, params_.search_step_deg);
        const int n = std::max(1, static_cast<int>(std::lround(params_.search_range_deg / step_deg)));
        const double half_deg = 0.5 * n * step_deg;

        const Eigen::Matrix3d R_w2c = worldToCamera(imu_rpy_deg);
        const double center_yaw = yawOf(bodyToWorld(imu_rpy_deg));
        const double pitch = params_.armor_pitch_deg * kDeg2Rad;

        double best_error = std::numeric_limits<double>::max();
        Eigen::Matrix3d best_R_ac = Eigen::Matrix3d::Identity();
        std::vector<cv::Point2f> best_proj;
        bool found = false;

        for (int i = 0; i <= n; ++i) {
            const double offset_deg = -half_deg + i * step_deg;
            const double psi = center_yaw + offset_deg * kDeg2Rad;

            const Eigen::Matrix3d R_aw = armorToWorldDT46(psi, pitch);
            const Eigen::Matrix3d R_ac = R_w2c * R_aw;

            cv::Mat R_cv;
            cv::eigen2cv(R_ac, R_cv);
            cv::Vec3d rvec;
            cv::Rodrigues(R_cv, rvec);

            std::vector<cv::Point2f> proj;
            cv::projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs, proj);
            if (proj.size() != image_points.size()) continue;

            double error = 0.0;
            for (size_t k = 0; k < image_points.size(); ++k) {
                error += cv::norm(image_points[k] - proj[k]);
            }
            if (!std::isfinite(error)) continue;

            if (error < best_error) {
                best_error = error;
                best_R_ac = R_ac;
                best_proj = proj;
                found = true;
            }
        }

        if (!found) return out;

        // 用与 pnp 完全相同的公式把胜出的 R_ac 还原成相机系 yaw
        const double r13 = best_R_ac(0, 2);
        const double r33 = best_R_ac(2, 2);
        double normalized_yaw = wrapRad(std::atan2(r13, r33) + M_PI);

        out.yaw_refined_deg = normalized_yaw * kRad2Deg;
        out.reproj_error = best_error;
        out.reprojected_points = std::move(best_proj);
        out.valid = (best_error <= params_.max_reproj_error_px);
        return out;
    }

}
