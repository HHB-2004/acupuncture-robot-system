#define _USE_MATH_DEFINES
#ifdef _WIN32
  #include <Windows.h>
#endif
#include <cmath>
#include <opencv2/opencv.hpp>
#include <iostream>
#include <math.h>
#include <iomanip>
#include <fstream>
#include <filesystem>  // 用于创建角点检测结果目录
#include <nlohmann/json.hpp>
#include "handeye_calib.hpp"

// 引入文件系统命名空间（C++17及以上支持）
namespace fs = std::filesystem;
using json = nlohmann::json;
using namespace std;
using namespace cv;
using namespace Eigen;

// 旋转向量（轴角）转3x3旋转矩阵（替代原欧拉角转换函数）
void rotVecToRotationMatrix(double rx, double ry, double rz, Mat& R) {
    // 旋转向量（rx, ry, rz）直接作为Rodrigues变换的输入
    Mat rot_vec = (Mat_<double>(3, 1) << rx, ry, rz);
    // 使用OpenCV的Rodrigues函数将旋转向量转换为旋转矩阵
    Rodrigues(rot_vec, R);
}

// 旋转矩阵转欧拉角（XYZ顺序）
Vector3d rotationMatrixToEulerAngles(Mat &R) {
    double sy = sqrt(R.at<double>(0,0) * R.at<double>(0,0) +  R.at<double>(1,0) * R.at<double>(1,0));
    bool singular = sy < 1e-6; // 奇异姿态判断

    double x, y, z;
    if (!singular) {
        x = atan2(R.at<double>(2,1), R.at<double>(2,2));
        y = atan2(-R.at<double>(2,0), sy);
        z = atan2(R.at<double>(1,0), R.at<double>(0,0));
    } else {
        x = atan2(-R.at<double>(1,2), R.at<double>(1,1));
        y = atan2(-R.at<double>(2,0), sy);
        z = 0;
    }
    return Vector3d(x * 180.0 / M_PI, y * 180.0 / M_PI, z * 180.0 / M_PI);
}

int main(int argc, char* argv[]) {

    #ifdef _WIN32
    SetConsoleOutputCP(CP_UTF8);
    SetConsoleCP(CP_UTF8);
    #endif

    // 1. 配置基础参数
    const fs::path dataRoot = argc > 1 ? fs::path(argv[1]) : fs::current_path();
    const string imageDir = (dataRoot / "cal_pic_new_coordinate").string() + fs::path::preferred_separator;
    const string cornerResultDir = (dataRoot / "result_pic").string() + fs::path::preferred_separator;
    const Size chessboardSize(11, 8);                         // 标定板内角点数量（宽x高）
    const float squareSize = 15.0f;                           // 标定板方格尺寸（单位：mm）
    const string calibResultFile = (dataRoot / "hand_eye_calibration_result.yaml").string();

    // 2. 机械臂末端位姿参数
    const vector<vector<double>> endEffectorPoses = {
        //cla_pic_new_coordinate
        {-308.94,47.35,104.68,0.544,-3.101,0.104},
        {-185.11,170.99,104.68,0.324,-3.369,0.216},
        {-185.14,171.00,104.72,0.313,-2.858,0.107},
        {-281.14,168.41,104.69,0.140,-2.961,-0.155},
        {-281.16,168.41,104.73,0.136,-3.335,0.142},
        {-236.33,-210.33,139.09,0.139,-2.888,0.083},
        {-236.32,-210.34,139.09,0.399,2.999,0.113},
        {-317.54,-213.95,139.11,0.414,3.063,0.223},
        {-272.48,-213.95,57.51,0.436,3.248,0.002},
        {-289.28,-190.35,159.51,0.008,3.156,-0.485},
        {-225.68,-74.76,215.91,0.013,-3.072,-0.334},
        {-214.85,135.66,215.92,0.062,-3.371,-0.319},
        {-295.28,70.85,215.91,0.276,2.933,0.497},
        {-175.29,-54.64,215.92,0.357,3.092,0.075},
        {-237.16,-33.44,215.87,0.360,3.095,0.261},
        {-230.03,89.93,197.49,0.625,3.310,-0.014}
    };

    // 3. 定义相机内参
    CameraIntrinsics camIntrinsics;
    camIntrinsics.cameraMatrix = (Mat_<double>(3, 3) <<
        880.5793, 0.0,   642.3705,
        0.0,    880.7982, 384.2324,
        0.0,    0.0,     1.0
    );

    camIntrinsics.distCoeffs = (Mat_<double>(5, 1) <<
        0.1257, -0.2797, 0.0, 0.0, 0.0
    );
    cout << "[成功] 相机内参已直接在代码中配置完成" << endl;

    // 4. 处理机械臂位姿
    vector<Mat> R_gripper2base;
    vector<Mat> t_gripper2base;
    vector<Mat> R_base2gripper;
    vector<Mat> t_base2gripper;
    Mat R_cam2base(3, 3, CV_64FC1);
    Mat t_cam2base(3, 1, CV_64FC1);

    cout << "\n===== 开始处理机械臂位姿 =====\n";
    int i = 0;
    for (const auto& pose : endEffectorPoses) {
        double x = pose[0], y = pose[1], z = pose[2];
        double rx = pose[3], ry = pose[4], rz = pose[5];

        Mat R_g2b(3, 3, CV_64FC1);
        rotVecToRotationMatrix(rx, ry, rz, R_g2b);

        Mat t_g2b = (Mat_<double>(3, 1) << x, y, z);

        Mat R_b2g(3, 3, CV_64FC1);
        Mat t_b2g(3, 1, CV_64FC1);
        transpose(R_g2b, R_b2g);
        t_b2g = -R_b2g * t_g2b;

        R_gripper2base.push_back(R_g2b);
        t_gripper2base.push_back(t_g2b);
        R_base2gripper.push_back(R_b2g);
        t_base2gripper.push_back(t_b2g);

        cout << "R_gripper2base_" << i << endl << R_gripper2base[i] << endl;
        cout << "R_base2gripper_" << i << endl << R_base2gripper[i] << endl;
        cout << "t_gripper2base_" << i << endl << t_gripper2base[i] << endl;
        cout << "t_base2gripper_" << i << endl << t_base2gripper[i] << endl;
        cout << "[成功] 机械臂位姿转换完成（含逆变换）" << endl;

        i++;
    }

    // 5. 处理标定图像
    vector<Mat> R_target2cam;
    vector<Mat> t_target2cam;
    vector<string> imageFiles;

    // 新增：保存所有图像的角点和位姿数据（用于重投影误差计算）
    vector<vector<Point2f>> allImageCorners;
    vector<vector<Point3f>> allObjectCorners;
    vector<Mat> allRvecs, allTvecs;

    // 5.1 创建角点检测结果目录
    if (!fs::exists(cornerResultDir)) {
        fs::create_directory(cornerResultDir);
        cout << "\n[信息] 已创建角点检测结果目录：" << cornerResultDir << endl;
    }

    // 5.2 生成图像文件名列表
    for (size_t i = 0; i < endEffectorPoses.size(); i++) {
        imageFiles.push_back(imageDir + to_string(i) + "_Color.png");
    }

    // 5.3 批量处理图像
    cout << "\n===== 开始处理标定图像 =====\n";
    for (size_t i = 0; i < imageFiles.size(); i++) {
        Mat image = imread(imageFiles[i]);
        if (image.empty()) {
            cerr << "[错误] 无法加载图像：" << imageFiles[i] << endl;
            continue;
        }
        cout << "\n[调试] 处理图像 " << i << "：" << imageFiles[i] << "（尺寸：" << image.cols << "x" << image.rows << "）" << endl;

        vector<Point2f> imageCorners;
        Mat gray;
        cvtColor(image, gray, COLOR_BGR2GRAY);
        bool cornerFound = findChessboardCorners(gray, chessboardSize, imageCorners,
            CALIB_CB_ADAPTIVE_THRESH | CALIB_CB_NORMALIZE_IMAGE | CALIB_CB_FAST_CHECK);

        if (cornerFound) {
            cornerSubPix(gray, imageCorners, Size(5, 5), Size(-1, -1),
                TermCriteria(TermCriteria::EPS + TermCriteria::MAX_ITER, 30, 0.001));
            drawChessboardCorners(image, chessboardSize, imageCorners, cornerFound);

            // 绘制带箭头和名称的标定板坐标系
            vector<Point3f> objectCorners;
            for (int y = 0; y < chessboardSize.height; y++) {
                for (int x = 0; x < chessboardSize.width; x++) {
                    objectCorners.push_back(Point3f(x * squareSize, y * squareSize, 0.0f));
                }
            }

            Mat rvec(3, 1, CV_64FC1), tvec(3, 1, CV_64FC1);
            solvePnP(objectCorners, imageCorners, camIntrinsics.cameraMatrix, camIntrinsics.distCoeffs,
                    rvec, tvec, false, SOLVEPNP_IPPE);
            solvePnPRefineLM(objectCorners, imageCorners,
                 camIntrinsics.cameraMatrix, camIntrinsics.distCoeffs,
                 rvec, tvec);

            Mat R_t2c(3, 3, CV_64FC1);
            Rodrigues(rvec, R_t2c);

            R_target2cam.push_back(R_t2c);
            t_target2cam.push_back(tvec);

            // 新增：保存当前图像的角点和位姿数据
            allImageCorners.push_back(imageCorners);
            allObjectCorners.push_back(objectCorners);
            allRvecs.push_back(rvec);
            allTvecs.push_back(tvec);

            // 打印当前图像的位姿信息
            cout << "图像 " << i << " 的R_target2cam:\n" << R_t2c << endl;

            Eigen::Matrix3d eigen_R_t2c;
            for (int row = 0; row < 3; ++row) {
                for (int col = 0; col < 3; ++col) {
                    eigen_R_t2c(row, col) = R_t2c.at<double>(row, col);
                }
            }
            Eigen::Vector3d euler_angles = eigen_R_t2c.eulerAngles(0, 1, 2) * 180.0 / M_PI;
            cout << "图像 " << i << " 的欧拉角 (滚转, 俯仰, 偏航)："
                << fixed << setprecision(3)
                << euler_angles[0] << "°, "
                << euler_angles[1] << "°, "
                << euler_angles[2] << "°" << endl;

            cout << "图像 " << i << " 的t_target2cam (单位：mm):\n" << tvec << endl;
            cout << "[成功] 图像 " << i << " 位姿计算完成" << endl;

            const float axis_len = squareSize * 3;
            const int arrow_thickness = 2;
            const float font_scale = 0.5;

            Point3f origin_3d(0, 0, 0);
            Point3f x_axis_end_3d(axis_len, 0, 0);
            Point3f y_axis_end_3d(0, axis_len, 0);
            Point3f z_axis_end_3d(0, 0, axis_len);

            vector<Point3f> axis_points_3d = {origin_3d, x_axis_end_3d, y_axis_end_3d, z_axis_end_3d};
            vector<Point2f> axis_points_2d;
            projectPoints(axis_points_3d, rvec, tvec, camIntrinsics.cameraMatrix, camIntrinsics.distCoeffs, axis_points_2d);

            Point2f origin_2d = axis_points_2d[0];
            Point2f x_end_2d = axis_points_2d[1];
            Point2f y_end_2d = axis_points_2d[2];
            Point2f z_end_2d = axis_points_2d[3];

            arrowedLine(image, origin_2d, x_end_2d, Scalar(0, 0, 255), arrow_thickness, LINE_AA, 0, 0.1);
            arrowedLine(image, origin_2d, y_end_2d, Scalar(0, 255, 0), arrow_thickness, LINE_AA, 0, 0.1);
            arrowedLine(image, origin_2d, z_end_2d, Scalar(255, 0, 0), arrow_thickness, LINE_AA, 0, 0.1);

            putText(image, "X", x_end_2d + Point2f(5, 5), FONT_HERSHEY_SIMPLEX, font_scale, Scalar(0, 0, 255), 1);
            putText(image, "Y", y_end_2d + Point2f(5, 5), FONT_HERSHEY_SIMPLEX, font_scale, Scalar(0, 255, 0), 1);
            putText(image, "Z", z_end_2d + Point2f(5, 5), FONT_HERSHEY_SIMPLEX, font_scale, Scalar(255, 0, 0), 1);

            // 保存角点检测结果
            string cornerSavePath = cornerResultDir + "result_" + to_string(i) + ".png";
            if (imwrite(cornerSavePath, image)) {
                cout << "[成功] 角点检测结果（含坐标系）已保存：" << cornerSavePath << endl;
            } else {
                cerr << "[警告] 无法保存角点检测结果：" << cornerSavePath << endl;
            }
            imshow("角点检测与坐标系结果", image);
            waitKey(300);
        } else {
            cerr << "[错误] 图像 " << i << " 未检测到标定板角点" << endl;
            continue;
        }

        // 构建标定板3D世界坐标
        // vector<Point3f> objectCorners;
        // for (int y = 0; y < chessboardSize.height; y++) {
        //     for (int x = 0; x < chessboardSize.width; x++) {
        //         objectCorners.push_back(Point3f(x * squareSize, y * squareSize, 0.0f));
        //     }
        // }

        // // 求解PnP
        // Mat rvec(3, 1, CV_64FC1);
        // Mat tvec(3, 1, CV_64FC1);
        // solvePnP(objectCorners, imageCorners, camIntrinsics.cameraMatrix, camIntrinsics.distCoeffs,
        //     rvec, tvec, false, SOLVEPNP_IPPE);
        // solvePnPRefineLM(objectCorners, imageCorners,
        //          camIntrinsics.cameraMatrix, camIntrinsics.distCoeffs,
        //          rvec, tvec);

        // // 旋转向量转旋转矩阵
        // Mat R_t2c(3, 3, CV_64FC1);
        // Rodrigues(rvec, R_t2c);

        // 存入位姿集合

    }
    destroyAllWindows();

    // 6. 校验有效数据数量
    if (R_base2gripper.size() < 3 || R_target2cam.size() < 3) {
        cerr << "\n[错误] 有效位姿数据不足3组，无法进行手眼标定" << endl;
        return -1;
    }
    if (R_base2gripper.size() != R_target2cam.size()) {
        cerr << "\n[错误] 机械臂位姿与相机位姿数量不匹配" << endl;
        return -1;
    }

    // 7. 执行手眼标定
    cout << "\n===== 开始执行眼在手外手眼标定 =====\n";
    calibrateHandEye(
        R_base2gripper,
        t_base2gripper,
        R_target2cam,
        t_target2cam,
        R_cam2base,
        t_cam2base,
        CALIB_HAND_EYE_DANIILIDIS
    );

    if (R_cam2base.empty() || t_cam2base.empty()) {
        cerr << "[错误] 手眼标定失败" << endl;
        return -1;
    }

    // 8. 输出标定结果
    cout << "\n===== 眼在手外手眼标定结果 =====\n";
    cout << "1. 机械臂基座到相机的旋转矩阵 R_cam2base:\n" << R_cam2base << endl << endl;
    cout << "2. 机械臂基座到相机的平移向量 t_cam2base（单位：mm）:\n" << t_cam2base << endl << endl;

    Vector3d eulerAngles = rotationMatrixToEulerAngles(R_cam2base);
    cout << "3. 旋转角（滚转, 俯仰, 偏航）（单位：度）:\n" << fixed << setprecision(3)
         << eulerAngles.x() << " , " << eulerAngles.y() << " , " << eulerAngles.z() << endl;

    // 9. 保存标定结果到YAML文件
    FileStorage fs(calibResultFile, FileStorage::WRITE);
    if (fs.isOpened()) {
        fs << "R_cam2base" << R_cam2base;
        fs << "t_cam2base" << t_cam2base;
        Mat eulerMat = (Mat_<double>(1, 3) << eulerAngles.x(), eulerAngles.y(), eulerAngles.z());
        fs << "euler_angles_deg" << eulerMat;
        fs << "camera_matrix" << camIntrinsics.cameraMatrix;
        fs << "dist_coeffs" << camIntrinsics.distCoeffs;
        fs.release();
        cout << "\n[成功] 标定结果及相机内参已保存到：" << calibResultFile << endl;
    } else {
        cerr << "[错误] 无法保存标定结果文件：" << calibResultFile << endl;
    }

    // 新增：计算并输出重投影误差
    cout << "\n===== 开始计算重投影误差 =====\n";
    double total_reproj_err = 0.0;
    int total_corner_count = 0;

    for (size_t i = 0; i < allImageCorners.size(); ++i) {
        const vector<Point2f>& imageCorners = allImageCorners[i];
        const vector<Point3f>& objectCorners = allObjectCorners[i];
        const Mat& rvec = allRvecs[i];
        const Mat& tvec = allTvecs[i];

        vector<Point2f> projectedCorners;
        projectPoints(objectCorners, rvec, tvec, camIntrinsics.cameraMatrix, camIntrinsics.distCoeffs, projectedCorners);

        double img_reproj_err = 0.0;
        for (size_t j = 0; j < imageCorners.size(); ++j) {
            double err = norm(imageCorners[j] - projectedCorners[j]);
            img_reproj_err += err;
        }
        int corner_count = imageCorners.size();
        double mean_img_err = img_reproj_err / corner_count;

        total_reproj_err += img_reproj_err;
        total_corner_count += corner_count;

        cout << "图像 " << i << " 平均重投影误差：" << fixed << setprecision(3) << mean_img_err << " 像素" << endl;
    }

    if (total_corner_count > 0) {
        double mean_total_err = total_reproj_err / total_corner_count;
        cout << "\n===== 重投影误差统计 =====\n";
        cout << "所有图像平均重投影误差：" << fixed << setprecision(3) << mean_total_err << " 像素" << endl;
        cout << "总角点数量：" << total_corner_count << endl;
    } else {
        cerr << "[错误] 无有效角点数据，无法计算重投影误差" << endl;
    }

    cout << "\n===== 标定流程全部完成 =====\n";

    cout << "按回车键退出...";
    cin.get();
    return 0;
}
