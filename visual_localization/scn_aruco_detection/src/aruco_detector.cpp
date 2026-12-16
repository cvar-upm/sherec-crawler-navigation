// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "scn_aruco_detection/aruco_detector.hpp"

#include "scn_aruco_detection/utils.hpp"

#include <opencv2/calib3d.hpp>

#include <iostream>
#include <filesystem>
#include <string_view>

#define INFO(...) std::cerr << "<INFO>>: " << __VA_ARGS__ << "\n"
#define ERROR(...) std::cerr << "<ERROR>>: " << __VA_ARGS__ << "\n"

using namespace scn_aruco_detection;
namespace fs = std::filesystem;

ArucoDetector::ArucoDetector()
: marker_size_{0.12},
  source_{"0"},
  api_id_{0},
  start_frame_{0},
  fps_{60},
  cam_width_{1280},
  cam_height_{720},
  cam_focus_{-1},
  cam_expo_{-1},
  cam_expo_on_{0.75},
  cam_expo_off_{0.25},
  show_{false},
  recording_{false},
  dict_name_{"4x4_50"},
  open_video_cap_{true}  //, detect_params_file_{}
{}

void ArucoDetector::set_marker_size(double size) { marker_size_ = size; }

void ArucoDetector::set_source(const std::string & source) { source_ = source; }

void ArucoDetector::set_api_id(int id) { api_id_ = id; }

void ArucoDetector::set_start_frame(int start_frame) { start_frame_ = start_frame; }

void ArucoDetector::set_fps(int fps) { fps_ = fps; }

void ArucoDetector::set_cam_width(int width) { cam_width_ = width; }

void ArucoDetector::set_cam_height(int height) { cam_height_ = height; }

void ArucoDetector::set_cam_focus(int focus) { cam_focus_ = focus; }

void ArucoDetector::set_cam_expo(int expo) { cam_expo_ = expo; }

void ArucoDetector::set_cam_expo_on(double expo_on) { cam_expo_on_ = expo_on; }

void ArucoDetector::set_cam_expo_off(double expo_off) { cam_expo_off_ = expo_off; }

void ArucoDetector::set_show(bool show) { show_ = show; }

void ArucoDetector::set_recording(bool recording) { recording_ = recording; }

void ArucoDetector::set_dict_name(const std::string & name) { dict_name_ = name; }

void ArucoDetector::set_calib_file(const std::string & filename) { calib_file_ = filename; }

void ArucoDetector::set_open_video_cap(bool open) { open_video_cap_ = open; }

void ArucoDetector::configure_camera(int cam_id)
{
  cap_.open(cam_id, api_id_);  // Until 5.X OpenCV this could not work properly
  cap_.set(cv::CAP_PROP_FRAME_WIDTH, cam_width_);
  cap_.set(cv::CAP_PROP_FRAME_HEIGHT, cam_height_);
  if (cam_focus_ >= 0) {
    INFO("Trying manual focus: " << cam_focus_);
    cap_.set(cv::CAP_PROP_AUTOFOCUS, 0);
    cap_.set(cv::CAP_PROP_FOCUS, cam_focus_);
  } else if (cam_focus_ < -1) {
    INFO("Trying autofocus");
    cap_.set(cv::CAP_PROP_AUTOFOCUS, 1);
  }
  if (cam_expo_ >= 0) {
    INFO("Trying manual exposure: " << cam_expo_);
    cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, cam_expo_off_);
    cap_.set(cv::CAP_PROP_EXPOSURE, cam_expo_);
  } else if (cam_expo_ < -1) {
    INFO("Trying autoexposure");
    cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, cam_expo_on_);
  }
  cv::Mat test_frame;
  cap_.read(test_frame);
  int cam_width_real  = test_frame.cols;
  int cam_height_real = test_frame.rows;
  bool cw_setted      = cam_width_ == cam_width_real;
  bool ch_setted      = cam_height_ == cam_height_real;
  if (!cw_setted || !ch_setted) {
    ERROR("Rejected camera size frame: " << cam_width_ << "x" << cam_height_);
    cap_.open(cam_id, api_id_);  // Until 5.X OpenCV this is not going to work properly
    cap_.read(test_frame);
    cam_width_real  = test_frame.cols;
    cam_height_real = test_frame.rows;
  }
  INFO("Using camera ID: " << cam_id);
  INFO("Camera resolution: " << cam_width_real << "x" << cam_height_real);
}

// TODO: Some parameters are unused, therefore it should be used or discarded
bool ArucoDetector::configure()
{
  if (open_video_cap_) {
    if (source_.empty()) {
      ERROR("source can't be empty!");
      return false;
    }
    if (std::isdigit(source_.at(0))) {
      int cam_id = std::stoi(source_);
      configure_camera(cam_id);
    } else {
      INFO("Opening source: " << source_);
      cap_.open(source_, api_id_);
    }
  }
  auto dict_id = get_dictionary_by_name(dict_name_);
  if (static_cast<int>(dict_id) < 0) {
    ERROR("Dictionary '" << dict_name_ << "' doesn't exist!");
    return false;
  }
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  detector_.setDictionary(cv::aruco::getPredefinedDictionary(dict_id));
#else
  dict_ = cv::aruco::getPredefinedDictionary(dict_id);
#endif
  cv::FileStorage fs;
  fs.open(calib_file_, cv::FileStorage::READ);
  if (!fs.isOpened()) {
    ERROR("Can't open calibration file '" << calib_file_ << "'!");
    return false;
  }
  constexpr auto CAM_MTX_KEY   = "camera_matrix";
  constexpr auto DIST_COEF_KEY = "distortion_coefficients";
  auto cam_mtx_node            = fs[CAM_MTX_KEY];
  auto dist_coef_node          = fs[DIST_COEF_KEY];
  if (cam_mtx_node.empty()) {
    ERROR("Not found '" << CAM_MTX_KEY << "' in file '" << calib_file_ << "'!");
    return false;
  }
  if (dist_coef_node.empty()) {
    ERROR("Not found '" << DIST_COEF_KEY << "' in file '" << calib_file_ << "'!");
    return false;
  }
  cam_mtx_node >> cam_mtx_;
  dist_coef_node >> dist_coef_;
  if (cam_mtx_.empty() || dist_coef_.empty()) {
    ERROR(
      "When reading information related to '" << CAM_MTX_KEY << "' or '" << DIST_COEF_KEY << "'!");
    return false;
  }
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  detector_.setDetectorParameters(cv::aruco::DetectorParameters());
#else
  detect_params_ = cv::aruco::DetectorParameters::create();
#endif
  return true;
}

std::vector<ArucoDetector::Detection> ArucoDetector::detect()
{
  cv::UMat frame;
  if (!cap_.read(frame)) {
    ERROR("Couldn't read next frame!");
    return {};
  }
  // TODO: Add filters if necessary
  return detect_from(frame);
}

std::vector<ArucoDetector::Detection> ArucoDetector::detect_from(const cv::UMat & frame)
{
  std::vector<ArucoDetector::Detection> result{};
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
  detector_.detectMarkers(frame, corners_, ids_, rejects_);
#else
  cv::aruco::detectMarkers(frame, dict_, corners_, ids_, detect_params_, rejects_);
#endif
  if (!ids_.empty()) {
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
    // Match estimatePoseSingleMarkers' default centered marker frame:
    // top-left, top-right, bottom-right, bottom-left; +Y points up.
    const float half_size = static_cast<float>(marker_size_) * 0.5f;
    const std::vector<cv::Point3f> object_points{
      {-half_size,  half_size, 0.0f},
      { half_size,  half_size, 0.0f},
      { half_size, -half_size, 0.0f},
      {-half_size, -half_size, 0.0f}};
    rvec_.resize(ids_.size());
    tvec_.resize(ids_.size());
#else
    cv::aruco::estimatePoseSingleMarkers(
      corners_, marker_size_, cam_mtx_, dist_coef_, rvec_, tvec_);
#endif
    result.reserve(ids_.size());
    for (std::size_t i = 0; i < ids_.size(); i++) {
#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
      if (!cv::solvePnP(
          object_points, corners_[i], cam_mtx_, dist_coef_,
          rvec_[i], tvec_[i], false, cv::SOLVEPNP_ITERATIVE))
      {
        continue;
      }
#endif
      const double x = tvec_[i][0];
      const double y = tvec_[i][1];
      const double z = tvec_[i][2];

      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }

      const double rx = rvec_[i][0];
      const double ry = rvec_[i][1];
      const double rz = rvec_[i][2];

      if (!std::isfinite(rx) || !std::isfinite(ry) || !std::isfinite(rz)) {
        continue;
      }

      cv::Mat rot_mat;
      cv::Rodrigues(rvec_[i], rot_mat);
      if (rot_mat.type() != CV_64F) {
        rot_mat.convertTo(rot_mat, CV_64F);
      }
      if (!cv::checkRange(rot_mat)) {
        continue;
      }
      result.emplace_back(ids_[i], x, y, z, rx, ry, rz, rot_mat);
    }
  }
  if (show_) {
    if (ids_.size() != 0) {
      cv::aruco::drawDetectedMarkers(frame, corners_, ids_);
    }
    // Draw axes only for poses that were successfully estimated and validated.
    for (const auto & detection : result) {
      cv::drawFrameAxes(
        frame, cam_mtx_, dist_coef_,
        cv::Vec3d(detection.rx, detection.ry, detection.rz),
        cv::Vec3d(detection.x, detection.y, detection.z), marker_size_ * 0.5);
    }
    cv::imshow("Detector", frame);
    char key = cv::waitKey(1);
    if (key == 'K') {
      std::exit(-1);
    }
  }
  return result;
}

ArucoDetector::~ArucoDetector() {}