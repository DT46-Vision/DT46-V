#ifndef PNP_H
#define PNP_H

#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include "rm_detector/detector.hpp"
#include <sensor_msgs/msg/camera_info.hpp>
#include <cmath>
#include <array>
#include <vector>
#include <opencv2/calib3d.hpp>

using namespace cv;
using namespace std;

namespace DT46_VISION {

    class PNP {
    public:
        // 构造函数，接受ROS 2日志器
        PNP(rclcpp::Logger logger) : logger_(logger) {}

        // 处理装甲板灯点坐标并返回 (dx, dy, dz)
        // R_ext/t_ext: 静态外参(后相机系 -> 前相机系)，传空则不做变换(前相机)
        std::tuple<double, double, double, double> processArmorCorners(
        const sensor_msgs::msg::CameraInfo::SharedPtr& cam_info,
        bool use_geometric_center, // 是否用图像几何中心替代标定光心
        const cv::Mat& frame,
        const Armor& armor,
        int class_id,
        const cv::Mat& R_ext = cv::Mat(),
        const cv::Mat& t_ext = cv::Mat(),
        std::array<float, 12>* corners = nullptr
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
