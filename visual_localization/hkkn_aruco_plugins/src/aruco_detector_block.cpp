// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "hkkn_aruco_plugins/aruco_detector_block.hpp"

#include <iostream>
#include <functional>
#include <rclcpp/rclcpp.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <cv_bridge/cv_bridge.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

using namespace hkkn_aruco_plugins;

// X-Macro: name, type
#define FOR_PROPERTIES(DO)     \
    DO(marker_size, double)    \
    DO(source, std::string)    \
    DO(api_id, int)            \
    DO(start_frame, int)       \
    DO(fps, int)               \
    DO(show, bool)             \
    DO(recording, bool)        \
    DO(dict_name, std::string) \
    DO(calib_file, std::string)

#define FOR_CAM_PROPS(DO) \
    DO(width, int)        \
    DO(height, int)       \
    DO(focus, int)        \
    DO(expo, int)         \
    DO(expo_on, double)   \
    DO(expo_off, double)

bpe::BlockResult ArucoDetectionBlock::configure(const bpe::BlockConfig &config)
{
    auto logger = rclcpp::get_logger("block_plugin_engine");
    RCLCPP_INFO_STREAM(logger, "Configuring ArucoDetectionBlock!");
#define check_and_set(name, type)                       \
    if (config[#name] && config[#name].IsScalar())      \
    {                                                   \
        detector_.set_##name(config[#name].as<type>()); \
    }
    FOR_PROPERTIES(check_and_set)
#undef check_and_set

    auto cam = config["cam"];
    if (cam && cam.IsMap())
    {
#define check_and_set(name, type)                        \
    if (cam[#name] && cam[#name].IsScalar())             \
    {                                                    \
        detector_.set_cam_##name(cam[#name].as<type>()); \
    }
        FOR_CAM_PROPS(check_and_set)
#undef check_and_set
    }
    constexpr auto BLACKBOAR_KEY = "blackboard";
    auto blackboard = config[BLACKBOAR_KEY];
    if (!blackboard || !blackboard.IsMap())
    {
        RCLCPP_ERROR_STREAM(logger, "You must have a '" << BLACKBOAR_KEY << "' key to hold blackboard keys!");
        return bpe::BlockResult::FAILURE;
    }
    if (blackboard["in_img"] && blackboard["in_img"].IsScalar())
    {
        blackboard_in_img_ = blackboard["in_img"].as<std::string>();
    }
    if (blackboard["out_pose"] && blackboard["out_pose"].IsScalar())
    {
        blackboard_out_pose_ = blackboard["out_pose"].as<std::string>();
    }
    detector_.set_open_video_cap(blackboard_in_img_.empty());
    if (!blackboard_in_img_.empty())
    {
        bb_in_img_.bind(blackboard_in_img_);
        inner_execute_ = &ArucoDetectionBlock::read_blackboard;
    }
    else
    {
        inner_execute_ = &ArucoDetectionBlock::read_source;
    }
    if (blackboard_out_pose_.empty())
    {
        RCLCPP_ERROR_STREAM(logger, "Output on blackboard should have a name!");
        return bpe::BlockResult::FAILURE;
    }
    else
    {
        bb_out_pose_.bind(blackboard_out_pose_);
    }
    auto result = detector_.configure();
    if (!result)
    {
        RCLCPP_ERROR_STREAM(logger, "Fail configuring aruco detector!");
        return bpe::BlockResult::FAILURE;
    }
    return bpe::BlockResult::SUCCESS;
}

bpe::ExecutionResult ArucoDetectionBlock::execute()
{
    try
    {
        auto result = std::invoke(inner_execute_, *this);
        return result;
    }
    catch (const cv::Exception &cv_exc)
    {
        auto logger = rclcpp::get_logger("block_plugin_engine");
        RCLCPP_ERROR_STREAM(logger, "OpenCV: " << cv_exc.what());
    }
    catch (const std::exception &exc)
    {
        auto logger = rclcpp::get_logger("block_plugin_engine");
        RCLCPP_ERROR_STREAM(logger, exc.what());
    }
    catch (...)
    {
        auto logger = rclcpp::get_logger("block_plugin_engine");
        RCLCPP_ERROR_STREAM(logger, "Unexpected exception has happened!");
    }
    return bpe::ExecutionResult::FAILURE;
}

bpe::ExecutionResult ArucoDetectionBlock::read_source()
{
    const std::vector<hkkn::ArucoDetector::Detection> &detections = detector_.detect();
    write_output(detections);
    return bpe::ExecutionResult::SUCCESS;
}

bpe::ExecutionResult ArucoDetectionBlock::read_blackboard()
{
    auto input_frame = bb_in_img_.read_access();
    if (input_frame.has_new_value())
    {
        auto img = input_frame.value();
        auto cv_ptr = cv_bridge::toCvCopy(img, sensor_msgs::image_encodings::BGR8);
        cv::UMat ocv_frame;
        cv_ptr->image.copyTo(ocv_frame);
        const std::vector<hkkn::ArucoDetector::Detection> &detections = detector_.detect_from(ocv_frame);
        write_output(detections);
    }
    return bpe::ExecutionResult::SUCCESS;
}

void ArucoDetectionBlock::write_output(const std::vector<hkkn::ArucoDetector::Detection> &detections)
{
    auto logger = rclcpp::get_logger("block_plugin_engine");
    if (detections.size() == 0)
    {
        RCLCPP_INFO_STREAM(logger, "No ArUco marker detected.");
        return;
    }
    if (detections.size() > 1)
    {
        RCLCPP_WARN_STREAM(logger, "More than one ArUco detected. Only using ArUco with id: " << detections[0].id);
    }
    auto header = std_msgs::msg::Header();
    header.frame_id = "camera_optical_frame"; // TODO: Make it configurable...
    header.stamp = rclcpp::Clock().now();
    auto pose_out_acc = bb_out_pose_.write_access();
    auto &pose_out = pose_out_acc.value();
    pose_out.header = header;
    const auto &detection = detections[0];
    const auto &rot_mat = detection.rmat;
    tf2::Matrix3x3 tf_rot(
        rot_mat[0][0], rot_mat[0][1], rot_mat[0][2],
        rot_mat[1][0], rot_mat[1][1], rot_mat[1][2],
        rot_mat[2][0], rot_mat[2][1], rot_mat[2][2]);
    tf2::Quaternion q;
    tf_rot.getRotation(q);
    q.normalize();
    if (!std::isfinite(q.x()) || !std::isfinite(q.y()) ||
        !std::isfinite(q.z()) || !std::isfinite(q.w()))
    {
        return; // discard marker
    }

    auto entry = last_quater_.find(detection.id);
    if (entry != last_quater_.end() && entry->second.dot(q) < 0.0)
    {
        q = tf2::Quaternion(-q.x(), -q.y(), -q.z(), -q.w());
    }
    last_quater_.insert_or_assign(entry, detection.id, q);
    pose_out.pose.pose.position.x = detection.x;
    pose_out.pose.pose.position.y = detection.y;
    pose_out.pose.pose.position.z = detection.z;
    pose_out.pose.pose.orientation = tf2::toMsg(q);
    for (int j = 0; j < 36; j++)
    {
        pose_out.pose.covariance[j] = 0.0;
    }

    // TODO: Improve covariance...
    // https://stackoverflow.com/questions/72530924/how-to-get-uncertainty-covariance-in-estimating-the-pose-of-aruco-marker-openc
    // https://ieeexplore.ieee.org/document/11574752 // As a start point for reasearching or implementing their solution
    // valores tipicos de covarianza para una camara
    pose_out.pose.covariance[0] = 0.3;  // x
    pose_out.pose.covariance[7] = 0.3;  // y
    pose_out.pose.covariance[14] = 0.3; // z
    pose_out.pose.covariance[21] = 0.3; // roll
    pose_out.pose.covariance[28] = 0.3; // pitch
    pose_out.pose.covariance[35] = 0.3; // yaw
}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(hkkn_aruco_plugins::ArucoDetectionBlock, bpe::IBlockPlugin)