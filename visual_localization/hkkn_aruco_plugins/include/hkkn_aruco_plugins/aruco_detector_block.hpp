// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HKKN_ARUCO_PLUGINS__ARUCO_DETECTOR_BLOCK_HPP_
#define HKKN_ARUCO_PLUGINS__ARUCO_DETECTOR_BLOCK_HPP_

#include "hkkn_aruco_plugins/visibility_control.h"

#include "block_plugin_engine/block_config.hpp"
#include "block_plugin_engine/iblock_plugin.hpp"
#include "block_plugin_engine/itimer_block.hpp"
#include "block_plugin_engine/typed_blackboard.hpp"

#include "hkkn_aruco_detection/aruco_detector.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <sensor_msgs/msg/image.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>

namespace hkkn_aruco_plugins
{
    namespace hkkn = hkkn_aruco_detection;
    using ImgMsg = sensor_msgs::msg::Image;
    using PoseMsg = geometry_msgs::msg::PoseWithCovarianceStamped;

    class ArucoDetectionBlock final
        : public bpe::IBlockPlugin,
          public bpe::ITimerBlock
    {
    public:
        bpe::BlockResult configure(const bpe::BlockConfig &config) override;
        bpe::ExecutionResult execute() override;

    private:
        using ExecuteMethod = bpe::ExecutionResult (ArucoDetectionBlock::*)();

        hkkn::ArucoDetector detector_;
        // bpe::TypedConsumer<cv::UMat> bb_in_img_;
        // I can't do this, because there's no support for cv::UMat on ROS2 type system...
        bpe::TypedConsumer<ImgMsg> bb_in_img_;
        bpe::TypedProducer<PoseMsg> bb_out_pose_;
        std::string blackboard_in_img_;
        std::string blackboard_out_pose_;
        ExecuteMethod inner_execute_;
        std::unordered_map<int, tf2::Quaternion> last_quater_;

        bpe::ExecutionResult read_source();
        bpe::ExecutionResult read_blackboard();
        void write_output(const std::vector<hkkn::ArucoDetector::Detection> &detections);
    };

} // namespace hkkn_aruco_plugins

#endif // HKKN_ARUCO_PLUGINS__ARUCO_DETECTOR_BLOCK_HPP_