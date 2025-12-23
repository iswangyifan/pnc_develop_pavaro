/******************************************************************************
 * Copyright 2023 The DeepWay Authors. All Rights Reserved.
 *****************************************************************************/
#ifndef RVIZ_DEEPWAY_PLUGINS__VISIBILITY_CONTROL_HPP_
#define RVIZ_DEEPWAY_PLUGINS__VISIBILITY_CONTROL_HPP_

#if defined _WIN32 || defined __CYGWIN__
  #ifdef __GNUC__
    #define RVIZ_DEEPWAY_PLUGINS_EXPORT __attribute__ ((dllexport))
    #define RVIZ_DEEPWAY_PLUGINS_IMPORT __attribute__ ((dllimport))
  #else
    #define RVIZ_DEEPWAY_PLUGINS_EXPORT __declspec(dllexport)
    #define RVIZ_DEEPWAY_PLUGINS_IMPORT __declspec(dllimport)
  #endif
  #ifdef RVIZ_DEEPWAY_PLUGINS_BUILDING_LIBRARY
    #define RVIZ_DEEPWAY_PLUGINS_PUBLIC RVIZ_DEEPWAY_PLUGINS_EXPORT
  #else
    #define RVIZ_DEEPWAY_PLUGINS_PUBLIC RVIZ_DEEPWAY_PLUGINS_IMPORT
  #endif
  #define RVIZ_DEEPWAY_PLUGINS_PUBLIC_TYPE RVIZ_DEEPWAY_PLUGINS_PUBLIC
  #define RVIZ_DEEPWAY_PLUGINS_LOCAL
#else
  #define RVIZ_DEEPWAY_PLUGINS_EXPORT __attribute__ ((visibility("default")))
  #define RVIZ_DEEPWAY_PLUGINS_IMPORT
  #if __GNUC__ >= 4
    #define RVIZ_DEEPWAY_PLUGINS_PUBLIC __attribute__ ((visibility("default")))
    #define RVIZ_DEEPWAY_PLUGINS_LOCAL  __attribute__ ((visibility("hidden")))
  #else
    #define RVIZ_DEEPWAY_PLUGINS_PUBLIC
    #define RVIZ_DEEPWAY_PLUGINS_LOCAL
  #endif
  #define RVIZ_DEEPWAY_PLUGINS_PUBLIC_TYPE
#endif

#endif  // RVIZ_DEEPWAY_PLUGINS__VISIBILITY_CONTROL_HPP_
