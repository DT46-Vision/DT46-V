#ifndef PNP_H
#define PNP_H

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include "rm_detector/detector.hpp"
#include <sensor_msgs/msg/camera_info.hpp>
#include <Eigen/Dense>
#include <cmath>
#include <vector>
#include <opencv2/calib3d.hpp>

using namespace cv;
using namespace std;

namespace DT46_VISION {

    // 单次 PnP 的完整中间量，供 yaw 精修复用（前相机系，单位 mm）
    struct PnpResult {
        bool ok = false;
        double dx = 0.0;
        double dy = 0.0;
        double dz = -1.0;
        double yaw_deg = 0.0;                       // 现有相机系 yaw（正对=0）
        cv::Vec3d tvec{0.0, 0.0, 0.0};              // 前相机系平移
        std::vector<cv::Point3f> object_points;     // DT46 顺序：左上/左下/右上/右下
        std::vector<cv::Point2f> image_points;      // 与 object_points 一一对应
        cv::Mat camera_matrix;
        cv::Mat dist_coeffs;
    };

    class PNP {
    public:
        // 构造函数，接受ROS 2日志器
        PNP(rclcpp::Logger logger) : logger_(logger) {}

        // 处理装甲板灯点坐标并返回 (dx, dy, dz, yaw)
        // R_ext/t_ext: 静态外参(后相机系 -> 前相机系)，传空则不做变换(前相机)
        std::tuple<double, double, double, double> processArmorCorners(
        const sensor_msgs::msg::CameraInfo::SharedPtr& cam_info,
        bool use_geometric_center, // 是否用图像几何中心替代标定光心
        const cv::Mat& frame,
        const Armor& armor,
        int class_id,
        const cv::Mat& R_ext = cv::Mat(),
        const cv::Mat& t_ext = cv::Mat()
        );

        // 同上，但同时返回精修需要的中间量（前相机系）
        PnpResult processArmorCornersEx(
        const sensor_msgs::msg::CameraInfo::SharedPtr& cam_info,
        bool use_geometric_center,
        const cv::Mat& frame,
        const Armor& armor,
        int class_id,
        const cv::Mat& R_ext = cv::Mat(),
        const cv::Mat& t_ext = cv::Mat()
        );

    private:
        rclcpp::Logger logger_;   // ROS 2日志器

        //  解析相机参数
        bool parseCameraInfo(const sensor_msgs::msg::CameraInfo::SharedPtr& msg, cv::Mat& K, cv::Mat& D);
        // 物体3D坐标选择
        std::vector<cv::Point3f> getObjectPoints(int object_size);
    };

}

#endif // PNP_H
