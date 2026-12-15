// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef HKKN_ARUCO_DETECTION__VISIBILITY_CONTROL_H_
#define HKKN_ARUCO_DETECTION__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
#ifdef __GNUC__
#define HKKN_ARUCO_DETECTION_EXPORT __attribute__((dllexport))
#define HKKN_ARUCO_DETECTION_IMPORT __attribute__((dllimport))
#else
#define HKKN_ARUCO_DETECTION_EXPORT __declspec(dllexport)
#define HKKN_ARUCO_DETECTION_IMPORT __declspec(dllimport)
#endif
#ifdef HKKN_ARUCO_DETECTION_BUILDING_LIBRARY
#define HKKN_ARUCO_DETECTION_PUBLIC HKKN_ARUCO_DETECTION_EXPORT
#else
#define HKKN_ARUCO_DETECTION_PUBLIC HKKN_ARUCO_DETECTION_IMPORT
#endif
#define HKKN_ARUCO_DETECTION_PUBLIC_TYPE HKKN_ARUCO_DETECTION_PUBLIC
#define HKKN_ARUCO_DETECTION_LOCAL
#else
#define HKKN_ARUCO_DETECTION_EXPORT __attribute__((visibility("default")))
#define HKKN_ARUCO_DETECTION_IMPORT
#if __GNUC__ >= 4
#define HKKN_ARUCO_DETECTION_PUBLIC __attribute__((visibility("default")))
#define HKKN_ARUCO_DETECTION_LOCAL __attribute__((visibility("hidden")))
#else
#define HKKN_ARUCO_DETECTION_PUBLIC
#define HKKN_ARUCO_DETECTION_LOCAL
#endif
#define HKKN_ARUCO_DETECTION_PUBLIC_TYPE
#endif

#endif // HKKN_ARUCO_DETECTION__VISIBILITY_CONTROL_H_
