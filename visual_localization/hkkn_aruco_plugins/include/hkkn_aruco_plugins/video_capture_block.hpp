// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HKKN_ARUCO_PLUGINS__ARUCO_DETECTOR_BLOCK_HPP_
#define HKKN_ARUCO_PLUGINS__ARUCO_DETECTOR_BLOCK_HPP_

#include "hkkn_aruco_plugins/visibility_control.h"

#include "block_plugin_engine/block_config.hpp"
#include "block_plugin_engine/iblock_plugin.hpp"
#include "block_plugin_engine/itimer_block.hpp"
#include "block_plugin_engine/typed_blackboard.hpp"

#include <opencv2/opencv.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace hkkn_aruco_plugins
{
    using ImgMsg = sensor_msgs::msg::Image;

    class VideoCaptureBlock final
        : public bpe::IBlockPlugin,
          public bpe::ITimerBlock
    {
    public:
        bpe::BlockResult configure(const bpe::BlockConfig &config) override;
        bpe::ExecutionResult execute() override;

    private:
        std::string source_{"0"};
        int api_id_{0};
        int start_frame_{0};
        int fps_{60};
        bool show_{false};
        int cam_width_{1280};
        int cam_height_{720};
        int cam_focus_{-1};
        int cam_expo_{-1};
        double cam_expo_on_{0.75};
        double cam_expo_off_{0.25};
        std::string blackboard_out_img_{""};
        cv::VideoCapture cap_;
        bpe::TypedProducer<ImgMsg> bb_out_img_;
        void configure_camera(int cam_id);
    };

} // namespace hkkn_aruco_plugins

#endif /*HKKN_ARUCO_PLUGINS__ARUCO_DETECTOR_BLOCK_HPP_*/