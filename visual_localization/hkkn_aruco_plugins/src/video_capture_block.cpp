// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "hkkn_aruco_plugins/video_capture_block.hpp"

#include <rclcpp/rclcpp.hpp>
#include <cv_bridge/cv_bridge.h>

using namespace hkkn_aruco_plugins;

#define FOR_PROPERTIES(DO)  \
    DO(source, std::string) \
    DO(api_id, int)         \
    DO(start_frame, int)    \
    DO(fps, int)            \
    DO(show, bool)

#define FOR_CAM_PROPS(DO) \
    DO(width, int)        \
    DO(height, int)       \
    DO(focus, int)        \
    DO(expo, int)         \
    DO(expo_on, double)   \
    DO(expo_off, double)

bpe::BlockResult VideoCaptureBlock::configure(const bpe::BlockConfig &config)
{
    auto logger = rclcpp::get_logger("block_plugin_engine");
    RCLCPP_INFO_STREAM(logger, "Configuring VideoCaptureBlock!");
    try
    {
#define check_and_set(name, type)                  \
    if (config[#name] && config[#name].IsScalar()) \
    {                                              \
        this->name##_ = config[#name].as<type>();  \
    }
        FOR_PROPERTIES(check_and_set)
#undef check_and_set
        auto cam = config["cam"];
        if (cam && cam.IsMap())
        {
#define check_and_set(name, type)                    \
    if (cam[#name] && cam[#name].IsScalar())         \
    {                                                \
        this->cam_##name##_ = cam[#name].as<type>(); \
    }
            FOR_CAM_PROPS(check_and_set)
#undef check_and_set
        }
    }
    catch (std::exception &e)
    {
        RCLCPP_ERROR_STREAM(logger, "Exception was raise: " << e.what());
        return bpe::BlockResult::FAILURE;
    }
    if (source_.empty())
    {
        RCLCPP_ERROR_STREAM(logger, "Key 'source' must hold a value!");
        return bpe::BlockResult::FAILURE;
    }
    if (std::isdigit(source_.at(0)))
    {
        int cam_id = std::stoi(source_);
        configure_camera(cam_id);
    }
    else
    {
        RCLCPP_INFO_STREAM(logger, "Opening source: " << source_);
        cap_.open(source_, api_id_);
    }
    constexpr auto BLACKBOAR_KEY = "blackboard";
    auto blackboard = config[BLACKBOAR_KEY];
    if (!blackboard || !blackboard.IsMap())
    {
        RCLCPP_ERROR_STREAM(logger, "You must have a '" << BLACKBOAR_KEY << "' key to hold blackboard keys!");
        return bpe::BlockResult::FAILURE;
    }
    if (blackboard["out_img"] && blackboard["out_img"].IsScalar())
    {
        blackboard_out_img_ = blackboard["out_img"].as<std::string>();
    }
    if (blackboard_out_img_.empty())
    {
        RCLCPP_ERROR_STREAM(logger, "You must configure a name for the output of the image in '" << BLACKBOAR_KEY << ".out_img'!");
        return bpe::BlockResult::FAILURE;
    }
    bb_out_img_.bind(blackboard_out_img_);
    return bpe::BlockResult::SUCCESS;
}

bpe::ExecutionResult VideoCaptureBlock::execute()
{
    auto logger = rclcpp::get_logger("block_plugin_engine");
    cv::Mat frame;
    if (!cap_.read(frame))
    {
        RCLCPP_WARN_STREAM(logger, "Empty frame read!");
        return bpe::ExecutionResult::FAILURE;
    }
    std_msgs::msg::Header header;
    header.frame_id = "camera";
    header.stamp = rclcpp::Clock().now();
    auto out_img = bb_out_img_.write_access();
    cv_bridge::CvImage img_bridge(header, sensor_msgs::image_encodings::BGR8, frame);
    img_bridge.toImageMsg(out_img.value());
    if (show_)
    {
        cv::imshow("VideoCaptureBlock", frame);
        char key = cv::waitKey(1);
        if (key == 'K')
        {
            std::exit(-1);
        }
    }
    return bpe::ExecutionResult::SUCCESS;
}

void VideoCaptureBlock::configure_camera(int cam_id)
{
    auto logger = rclcpp::get_logger("block_plugin_engine");
    cap_.open(cam_id, api_id_);
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, cam_width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, cam_height_);
    if (cam_focus_ >= 0)
    {
        RCLCPP_INFO_STREAM(logger, "Trying manual focus: " << cam_focus_);
        cap_.set(cv::CAP_PROP_AUTOFOCUS, 0);
        cap_.set(cv::CAP_PROP_FOCUS, cam_focus_);
    }
    else if (cam_focus_ < -1)
    {
        RCLCPP_INFO_STREAM(logger, "Trying autofocus");
        cap_.set(cv::CAP_PROP_AUTOFOCUS, 1);
    }
    if (cam_expo_ >= 0)
    {
        RCLCPP_INFO_STREAM(logger, "Trying manual exposure: " << cam_expo_);
        cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, cam_expo_off_);
        cap_.set(cv::CAP_PROP_EXPOSURE, cam_expo_);
    }
    else if (cam_expo_ < -1)
    {
        RCLCPP_INFO_STREAM(logger, "Trying autoexposure");
        cap_.set(cv::CAP_PROP_AUTO_EXPOSURE, cam_expo_on_);
    }
    cv::Mat test_frame;
    cap_.read(test_frame);
    int cam_width_real = test_frame.cols;
    int cam_height_real = test_frame.rows;
    bool cw_setted = cam_width_ == cam_width_real;
    bool ch_setted = cam_height_ == cam_height_real;
    if (!cw_setted || !ch_setted)
    {
        RCLCPP_ERROR_STREAM(logger, "Rejected camera size frame: " << cam_width_ << "x" << cam_height_);
        cap_.open(cam_id, api_id_); // Until 5.X OpenCV this is not going to work properly
        cap_.read(test_frame);
        cam_width_real = test_frame.cols;
        cam_height_real = test_frame.rows;
    }
    RCLCPP_INFO_STREAM(logger, "Using camera ID: " << cam_id);
    RCLCPP_INFO_STREAM(logger, "Camera resolution: " << cam_width_real << "x" << cam_height_real);
}

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(hkkn_aruco_plugins::VideoCaptureBlock, bpe::IBlockPlugin)