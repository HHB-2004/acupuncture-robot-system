#define _USE_MATH_DEFINES
#include <iostream>
#include <vector>
#include <fstream>
#include <string>
#include <opencv2/opencv.hpp>
#include <opencv2/calib3d.hpp>
#include <Eigen/Dense>
#include <cmath>  // 确保包含数学库头文件
#include <nlohmann/json.hpp>

using namespace std;
using namespace cv;
using namespace Eigen;
using json = nlohmann::json;

// 相机内参结构体
struct CameraIntrinsics {
    Mat cameraMatrix;  // 内参矩阵
    Mat distCoeffs;    // 畸变系数
    int width;         // 图像宽度
    int height;        // 图像高度
};

// 位姿结构体 (旋转矩阵 + 平移向量)
struct Pose {
    Mat rotation;      // 3x3 旋转矩阵
    Mat translation;   // 3x1 平移向量
};

// 从文件加载相机内参
// handeye_calib.cpp 中替换为以下函数
bool loadCameraIntrinsics(const string& filename, CameraIntrinsics& intrinsics, int camId = 1) {
    // 初始化内参默认值（D435i rectified图像畸变系数为0）
    intrinsics.cameraMatrix = Mat::eye(3, 3, CV_64FC1);
    intrinsics.distCoeffs = Mat::zeros(5, 1, CV_64FC1);
    intrinsics.width = 0;
    intrinsics.height = 0;

    // 1. 打开JSON文件（用C++标准库，避免编码问题）
    ifstream ifs(filename);
    if (!ifs.is_open()) {
        cerr << "[错误] 无法打开D435i.json: " << filename << endl;
        return false;
    }

    // 2. 用nlohmann::json解析（兼容性强，支持复杂键名）
    json j;
    try {
        j = json::parse(ifs);  // 关键：用nlohmann库解析，而非OpenCV
    } catch (const json::parse_error& e) {
        cerr << "[错误] JSON解析失败: " << e.what() << "，错误位置: 第" << e.byte << "字节" << endl;
        ifs.close();
        return false;
    }
    ifs.close();

    // 3. 构建键名（匹配你的JSON中 "rectified.x.fx" 格式，x为camId）
    string prefix = "rectified." + to_string(camId);
    vector<string> requiredKeys = {
        prefix + ".fx",   // 对应JSON中的 "rectified.1.fx" 等
        prefix + ".fy",
        prefix + ".ppx",
        prefix + ".ppy",
        prefix + ".width",
        prefix + ".height"
    };

    // 4. 检查JSON中是否存在所需键（避免键名拼写错误）
    for (const auto& key : requiredKeys) {
        if (!j.contains(key)) {
            cerr << "[错误] D435i.json中缺失键: " << key << endl;
            return false;
        }
        // 检查值是否为字符串类型（你的JSON中值是字符串，如 "638.992"）
        if (!j[key].is_string()) {
            cerr << "[错误] " << key << "的值类型错误，需为字符串（如\"638.992\"）" << endl;
            return false;
        }
    }

    // 5. 读取并转换内参值（字符串转double/int）
    try {
        double fx = stod(j[requiredKeys[0]].get<string>());  // fx = "rectified.x.fx" 的值
        double fy = stod(j[requiredKeys[1]].get<string>());
        double cx = stod(j[requiredKeys[2]].get<string>());  // ppx即主点x坐标（cx）
        double cy = stod(j[requiredKeys[3]].get<string>());  // ppy即主点y坐标（cy）
        intrinsics.width = stoi(j[requiredKeys[4]].get<string>());  // 图像宽度
        intrinsics.height = stoi(j[requiredKeys[5]].get<string>()); // 图像高度

        // 构建3x3内参矩阵（符合OpenCV内参矩阵格式）
        intrinsics.cameraMatrix = (Mat_<double>(3, 3) <<
            fx, 0, cx,    // 第一行：fx, 0, cx
            0, fy, cy,    // 第二行：0, fy, cy
            0,  0,  1     // 第三行：0, 0, 1
        );
    } catch (const std::invalid_argument& e) {
        cerr << "[错误] 内参值转换失败（非数字字符串）: " << e.what() << endl;
        return false;
    } catch (const std::out_of_range& e) {
        cerr << "[错误] 内参值超出范围: " << e.what() << endl;
        return false;
    }

    // 6. 输出加载成功日志（验证是否正确读取）
    cout << "[成功] 加载D435i.json的 " << prefix << " 内参: " << endl;
    cout << "内参矩阵:\n" << intrinsics.cameraMatrix << endl;
    cout << "图像尺寸: " << intrinsics.width << "x" << intrinsics.height << endl;
    return true;
}


// 旋转矩阵转欧拉角
Vector3d rotationMatrixToEulerAngles(const Mat& R) {
    // 严格检查矩阵尺寸
    if (R.rows != 3 || R.cols != 3) {
        cerr << "[错误] 旋转矩阵尺寸错误！需3x3，实际为" << R.rows << "x" << R.cols << endl;
        return Vector3d::Zero();
    }

    // 确保矩阵类型正确
    Mat R64;
    if (R.type() != CV_64FC1) {
        R.convertTo(R64, CV_64FC1);
    } else {
        R64 = R;
    }

    double sy = sqrt(R64.at<double>(0, 0) * R64.at<double>(0, 0) + R64.at<double>(1, 0) * R64.at<double>(1, 0));
    bool singular = sy < 1e-6;

    double x, y, z;
    if (!singular) {
        x = atan2(R64.at<double>(2, 1), R64.at<double>(2, 2));
        y = atan2(-R64.at<double>(2, 0), sy);
        z = atan2(R64.at<double>(1, 0), R64.at<double>(0, 0));
    } else {
        x = atan2(-R64.at<double>(1, 2), R64.at<double>(1, 1));
        y = atan2(-R64.at<double>(2, 0), sy);
        z = 0;
    }

    // 转换为度
    return Vector3d(x * 180 / M_PI, y * 180 / M_PI, z * 180 / M_PI);
}
