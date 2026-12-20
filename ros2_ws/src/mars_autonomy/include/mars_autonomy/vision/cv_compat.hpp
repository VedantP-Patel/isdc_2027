// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Cross-distro cv_bridge include wrapper for Ubuntu 22.04 Humble (.h) and 24.04+/26.04 (.hpp).

#ifndef MARS_AUTONOMY__VISION__CV_COMPAT_HPP_
#define MARS_AUTONOMY__VISION__CV_COMPAT_HPP_

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#endif  // MARS_AUTONOMY__VISION__CV_COMPAT_HPP_
