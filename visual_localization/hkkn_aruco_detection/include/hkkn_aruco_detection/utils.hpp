// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HKKN_ARUCO_DETECTION__UTILS_HPP_
#define HKKN_ARUCO_DETECTION__UTILS_HPP_

#include "hkkn_aruco_detection/visibility_control.h"

#include <opencv2/aruco/dictionary.hpp>

namespace hkkn_aruco_detection
{
    cv::aruco::PREDEFINED_DICTIONARY_NAME get_dictionary_by_name(const std::string &);
    cv::Ptr<cv::aruco::Dictionary> get_dictionary(const std::string &);
} // namespace hkkn_aurco_detection

#undef FOR_ARUCO_DICTS

#endif // HKKN_ARUCO_DETECTION__UTILS_HPP_