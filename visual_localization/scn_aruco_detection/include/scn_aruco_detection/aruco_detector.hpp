// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef SCN_ARUCO_DETECTION__ARUCO_DETECTOR_HPP_
#define SCN_ARUCO_DETECTION__ARUCO_DETECTOR_HPP_

#include "scn_aruco_detection/visibility_control.h"
#include <opencv2/opencv.hpp>
#include <opencv2/core/version.hpp>

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_detector.hpp>
#else
#include <opencv2/aruco.hpp>
#endif

namespace scn_aruco_detection
{

  class ArucoDetector
  {
  public:
    struct Detection
    {
      using Mat3x3 = std::array<std::array<double, 3>, 3>;
      int id{};
      double x{};
      double y{};
      double z{};
      double rx{};
      double ry{};
      double rz{};
      Mat3x3 rmat{};

      Detection() = default;
      Detection(int id, double x, double y, double z,
                double rx, double ry, double rz,
                const cv::Mat mat)
          : id(id), x(x), y(y), z(z), rx(rx), ry(ry), rz(rz)
      {
        for (int i = 0; i < 3; ++i)
          for (int j = 0; j < 3; ++j)
            rmat[i][j] = mat.at<double>(i, j);
      }
    };

    ArucoDetector();
    // Setters
    void set_marker_size(double size);
    void set_source(const std::string &source);
    void set_api_id(int id);
    void set_start_frame(int frame);
    void set_fps(int fps);
    void set_cam_width(int width);
    void set_cam_height(int height);
    void set_cam_focus(int focus);
    void set_cam_expo(int expo);
    void set_cam_expo_on(double expo_on);
    void set_cam_expo_off(double expo_off);
    void set_show(bool show);
    void set_recording(bool recording);
    void set_dict_name(const std::string &name);
    void set_calib_file(const std::string &filename);
    void set_open_video_cap(bool open);
    // void set_detect_params_file(const std::string &filename);
    bool configure();
    /**
     * @brief Read images and process them to detect ArUcos
     */
    std::vector<Detection> detect();
    std::vector<Detection> detect_from(const cv::UMat &); // You provide the image
    virtual ~ArucoDetector();

  private:
    /*** ROS2 parameters ***/
    double marker_size_;
    // int marker_id_; // Not need, there's only one marker
    std::string source_;
    // std::string file_;
    int api_id_;
    int start_frame_;
    int fps_;
    int cam_width_;
    int cam_height_;
    int cam_focus_;
    int cam_expo_;
    double cam_expo_on_;
    double cam_expo_off_;
    bool show_;
    bool recording_; /**< New, not from calibrate */
    std::string dict_name_;
    std::string calib_file_;
    bool open_video_cap_;
    // std::string detect_params_file_;

    /*** Inner values ***/
    cv::VideoCapture cap_;
    cv::Mat cam_mtx_;
    cv::Mat dist_coef_;
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    cv::aruco::ArucoDetector detector_;
#else
    cv::Ptr<cv::aruco::Dictionary> dict_;
    cv::Ptr<cv::aruco::DetectorParameters> detect_params_;
#endif
    std::vector<std::vector<cv::Point2f>> corners_;
    std::vector<int> ids_;
    std::vector<std::vector<cv::Point2f>> rejects_;
    std::vector<cv::Vec3d> rvec_; /**< Vector de rotaciones */
    std::vector<cv::Vec3d> tvec_; /**< Vector de traslaciones */
    void configure_camera(int cam_id);
  };

} // namespace scn_aruco_detection

#endif // SCN_ARUCO_DETECTION__ARUCO_DETECTOR_HPP_
