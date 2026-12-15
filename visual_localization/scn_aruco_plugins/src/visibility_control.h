// SPDX-FileCopyrightText: 2026 Universidad Politécnica de Madrid (UPM) - CVAR-UPM
// SPDX-License-Identifier: BSD-3-Clause

#ifndef SCN_ARUCO_PLUGINS__VISIBILITY_CONTROL_H_
#define SCN_ARUCO_PLUGINS__VISIBILITY_CONTROL_H_

// This logic was borrowed (then namespaced) from the examples on the gcc wiki:
//     https://gcc.gnu.org/wiki/Visibility

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define SCN_ARUCO_PLUGINS_EXPORT __attribute__ ((dllexport))
    #define SCN_ARUCO_PLUGINS_IMPORT __attribute__ ((dllimport))
  #else
    #define SCN_ARUCO_PLUGINS_EXPORT __declspec(dllexport)
    #define SCN_ARUCO_PLUGINS_IMPORT __declspec(dllimport)
  #endif
  #ifdef SCN_ARUCO_PLUGINS_BUILDING_LIBRARY
    #define SCN_ARUCO_PLUGINS_PUBLIC SCN_ARUCO_PLUGINS_EXPORT
  #else
    #define SCN_ARUCO_PLUGINS_PUBLIC SCN_ARUCO_PLUGINS_IMPORT
  #endif
  #define SCN_ARUCO_PLUGINS_PUBLIC_TYPE SCN_ARUCO_PLUGINS_PUBLIC
  #define SCN_ARUCO_PLUGINS_LOCAL
#else
  #define SCN_ARUCO_PLUGINS_EXPORT __attribute__ ((visibility("default")))
  #define SCN_ARUCO_PLUGINS_IMPORT
  #if __GNUC__ >= 4
    #define SCN_ARUCO_PLUGINS_PUBLIC __attribute__ ((visibility("default")))
    #define SCN_ARUCO_PLUGINS_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define SCN_ARUCO_PLUGINS_PUBLIC
    #define SCN_ARUCO_PLUGINS_LOCAL
  #endif
  #define SCN_ARUCO_PLUGINS_PUBLIC_TYPE
#endif

#endif  // SCN_ARUCO_PLUGINS__VISIBILITY_CONTROL_H_
