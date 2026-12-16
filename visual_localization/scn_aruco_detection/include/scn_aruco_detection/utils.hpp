// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef SCN_ARUCO_DETECTION__UTILS_HPP_
#define SCN_ARUCO_DETECTION__UTILS_HPP_

#include "scn_aruco_detection/visibility_control.h"

#include <string>
#include <opencv2/core/version.hpp>

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_dictionary.hpp>
#else
#include <opencv2/aruco/dictionary.hpp>
#endif

namespace scn_aruco_detection
{
    // The enum name and the dictionary return type changed in OpenCV 4.7.
    using ArucoPredefinedDictionary = decltype(cv::aruco::DICT_4X4_50);
    using ArucoDictionary = decltype(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50));

    ArucoPredefinedDictionary get_dictionary_by_name(const std::string &);
    ArucoDictionary get_dictionary(const std::string &);
} // namespace hkkn_aurco_detection

#undef FOR_ARUCO_DICTS

#endif // SCN_ARUCO_DETECTION__UTILS_HPP_