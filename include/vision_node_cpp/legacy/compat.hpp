// 兼容头：OpenCV 5 把部分 2D 形状与标定接口从 imgproc / calib3d 移出，
// 统一从这里进，Ubuntu 上的 4.x 与 5.x 都能编。
#pragma once

#include <opencv2/core/version.hpp>

#if defined(CV_VERSION_MAJOR) && CV_VERSION_MAJOR >= 5
#include <opencv2/geometry/2d.hpp>   // contourArea / minAreaRect / fitEllipse
#include <opencv2/calib.hpp>         // calibrateCamera 等
#include <opencv2/objdetect.hpp>     // findChessboardCorners 等
#endif
