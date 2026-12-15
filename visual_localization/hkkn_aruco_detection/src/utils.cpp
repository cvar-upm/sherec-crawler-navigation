// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#include "hkkn_aruco_detection/utils.hpp"

#include <cctype>    // std::tolower
#include <algorithm> // std::equal

// X-Macro (https://en.wikipedia.org/wiki/X_macro), for be more mantainable
#define FOR_ARUCO_DICTS(DO) \
    DO(DICT_4X4_50)         \
    DO(DICT_4X4_100)        \
    DO(DICT_4X4_250)        \
    DO(DICT_4X4_1000)       \
    DO(DICT_5X5_50)         \
    DO(DICT_5X5_100)        \
    DO(DICT_5X5_250)        \
    DO(DICT_5X5_1000)       \
    DO(DICT_6X6_50)         \
    DO(DICT_6X6_100)        \
    DO(DICT_6X6_250)        \
    DO(DICT_6X6_1000)       \
    DO(DICT_7X7_50)         \
    DO(DICT_7X7_100)        \
    DO(DICT_7X7_250)        \
    DO(DICT_7X7_1000)       \
    DO(DICT_ARUCO_ORIGINAL) \
    DO(DICT_APRILTAG_16h5)  \
    DO(DICT_APRILTAG_25h9)  \
    DO(DICT_APRILTAG_36h10) \
    DO(DICT_APRILTAG_36h11) \
    // DO(DICT_ARUCO_MIP_36h12)

// using namespace hkkn_aruco_detection;
namespace hkkn_aruco_detection
{
    using ArucoPredefinedDictionary = cv::aruco::PREDEFINED_DICTIONARY_NAME;

    bool ichar_equals(char a, char b)
    {
        return std::tolower(static_cast<unsigned char>(a)) ==
               std::tolower(static_cast<unsigned char>(b));
    }

    bool iequals(const std::string &a, const std::string &b)
    {
        return a.size() == b.size() &&
               std::equal(a.begin(), a.end(), b.begin(), ichar_equals);
    }

    ArucoPredefinedDictionary get_dictionary_by_name(const std::string &name)
    {
        const std::string long_name = "DICT_" + name;
        using namespace cv::aruco;
#define check_name(id)                                 \
    if (iequals(#id, name) || iequals(#id, long_name)) \
        return id;
        FOR_ARUCO_DICTS(check_name)
#undef check_name
        return static_cast<ArucoPredefinedDictionary>(-1);
    }

    cv::Ptr<cv::aruco::Dictionary> get_dictionary(const std::string &name)
    {
        if (0 <= name.at(0) && name.at(0) <= 9)
        {
            int name_id = std::stoi(name);
            return cv::aruco::getPredefinedDictionary(name_id);
        }
        auto pred_dict = get_dictionary_by_name(name);
        int name_id = static_cast<ArucoPredefinedDictionary>(pred_dict);
        // In case of fail, the default dictionary is going to be supplied
        return cv::aruco::getPredefinedDictionary(name_id);
    }

} // namespace hkkn_aruco_detection