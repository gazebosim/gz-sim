/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
*/
#ifndef GZ_SIM_TEST_HELPERS_SKYTESTCUBE_HH_
#define GZ_SIM_TEST_HELPERS_SKYTESTCUBE_HH_

#include <array>
#include <cmath>
#include <cstdlib>

/// \brief Face colours of test/media/sky_test_cube.dds, in DDS face order
/// +X -X +Y -Y +Z -Z: one hue per face (red, yellow, green, cyan, blue,
/// magenta), each face uniform.
constexpr std::array<std::array<int, 3>, 6> kSkyTestCubeFaces = {{
    {220, 40, 40}, {180, 180, 30}, {40, 220, 40},
    {30, 180, 180}, {40, 40, 220}, {180, 30, 180}}};

/// \brief A camera shows the cubemap texel values sRGB encoded.
inline int SrgbEncode(int _value)
{
  double c = _value / 255.0;
  c = c <= 0.0031308 ? 12.92 * c : 1.055 * std::pow(c, 1.0 / 2.4) - 0.055;
  return static_cast<int>(std::lround(c * 255.0));
}

/// \brief Index of the face whose colour a camera pixel shows, within
/// _tol of each channel, or -1 if it shows none of them.
inline int SkyTestCubeFace(const unsigned char *_rgb, int _tol)
{
  for (size_t f = 0; f < kSkyTestCubeFaces.size(); ++f)
  {
    bool match = true;
    for (int c = 0; c < 3; ++c)
    {
      if (std::abs(_rgb[c] - SrgbEncode(kSkyTestCubeFaces[f][c])) > _tol)
        match = false;
    }
    if (match)
      return static_cast<int>(f);
  }
  return -1;
}

#endif
