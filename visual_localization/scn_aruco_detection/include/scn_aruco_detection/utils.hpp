// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef SCN_ARUCO_DETECTION__UTILS_HPP_
#define SCN_ARUCO_DETECTION__UTILS_HPP_

#include "scn_aruco_detection/visibility_control.h"

#include <opencv2/aruco/dictionary.hpp>

namespace scn_aruco_detection
{
    cv::aruco::PREDEFINED_DICTIONARY_NAME get_dictionary_by_name(const std::string &);
    cv::Ptr<cv::aruco::Dictionary> get_dictionary(const std::string &);
} // namespace hkkn_aurco_detection

#undef FOR_ARUCO_DICTS

#endif // SCN_ARUCO_DETECTION__UTILS_HPP_