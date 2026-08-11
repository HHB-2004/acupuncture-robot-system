// handeye_calib.hpp 完整修改后内容：
#ifndef HANDEYE_CALIB_HPP
#define HANDEYE_CALIB_HPP
#include <opencv2/opencv.hpp>
#include <iostream>
#include <math.h>
#include <nlohmann/json.hpp>
#include <fstream>
#include <Eigen/Dense>  // 新增：引入Eigen头文件（因使用Eigen::Vector3d）

using json = nlohmann::json;
using namespace std;
using namespace cv;
using namespace Eigen;  // 新增：启用Eigen命名空间

// 1. 相机内参结构体（适配handeye_calib.cpp的实现）
struct CameraIntrinsics {
    cv::Mat cameraMatrix;  // 内参矩阵（原matrix改为cameraMatrix，与cpp实现一致）
    cv::Mat distCoeffs;    // 畸变系数
    int width;             // 新增：图像宽度（cpp实现中用到）
    int height;            // 新增：图像高度（cpp实现中用到）
};

// 2. 位姿结构体（新增：cpp中用到的Pose结构体）
struct Pose {
    Mat rotation;      // 3x3 旋转矩阵
    Mat translation;   // 3x1 平移向量
};

// 3. 函数声明（与cpp实现完全匹配）
Mat R_T2HomogeneousMatrix(const Mat& R, const Mat& T);  // 原声明正确，cpp需实现
void HomogeneousMtr2RT(Mat& HomoMtr, Mat& R, Mat& T);   // 原声明正确，cpp需实现
bool isRotatedMatrix(Mat& R);                           // 原声明正确，cpp需实现
Mat eulerAngleToRotateMatrix(const Mat& eulerAngle, const std::string& seq);  // 原声明正确
Mat quaternionToRotatedMatrix(const Vec4d& q);          // 原声明正确
Mat attitudeVectorToMatrix(const Mat& m, bool useQuaternion, const string& seq);  // 原声明正确
void getRT_fromTxt(double data[], Mat& R, Mat& T);       // 原声明正确，cpp需实现

// 4. 修改inputParameter声明（与cpp实现匹配，移除深度相机参数）
void inputParameter(
    cv::Mat _infrared_image,
    cv::Size _board_size,
    double _step_length,
    const CameraIntrinsics& rgbIntrinsics,
    cv::Mat& pnp_R,
    cv::Mat& pnp_t
);

// 5. 修改rotationMatrixToEulerAngles声明（返回值改为Eigen::Vector3d，参数加const）
Eigen::Vector3d rotationMatrixToEulerAngles(const cv::Mat& R);

// 6. 修改loadIntrinsics声明（适配cpp实现，返回带width/height的CameraIntrinsics）
CameraIntrinsics loadIntrinsics(const std::string& jsonPath, int rectifiedIndex);

// 7. 加载机械臂位姿函数声明（新增：cpp中实现了该函数，需声明）
bool loadRobotPoses(const string& filename, vector<Pose>& robotPoses);

// 8. 检测标定板角点函数声明（新增：cpp中实现了该函数，需声明）
bool detectChessboardCorners(const Mat& image, Size boardSize, vector<Point2f>& corners);

// 9. 手眼标定函数声明（新增：cpp中实现了该函数，需声明）
bool handEyeCalibration(const vector<Pose>& robotPoses, const vector<Pose>& cameraPoses,
                       Mat& R_cam2base, Mat& t_cam2base);

//
bool loadCameraIntrinsics(const string& filename, CameraIntrinsics& intrinsics, int camId = 1);


// 全局常量声明（修正：cpp中未定义该PI，注释或删除）
// extern const double PI;

#endif // HANDEYE_CALIB_HPP
