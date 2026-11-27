/**
 * @file pinhole.hpp
 * @brief A pinhole camera's intrinsics and image size.
 */

#pragma once

namespace sighthound_perception
{

/// A pinhole camera's intrinsics and image size.
struct Pinhole
{
    double fx = 0.0;  ///< Focal length along x, px.
    double fy = 0.0;  ///< Focal length along y, px.
    double cx = 0.0;  ///< Principal point x, px.
    double cy = 0.0;  ///< Principal point y, px.
    int width = 0;    ///< px.
    int height = 0;   ///< px.
};

}  // namespace sighthound_perception
