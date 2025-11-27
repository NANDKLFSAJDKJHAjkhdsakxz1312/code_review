#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <exception>
#include <fstream>
#include <stdexcept>

#include "controller/message.h"

/**
 * @file control_tools.h
 * Contains helper functions for writing control loops.
 */

namespace controller {

/**
 * Determines whether the given elbow configuration is valid or not.
 *
 * @param[in] elbow Elbow configuration.
 *
 * @return True if valid, otherwise false.
 */
inline bool isValidElbow(const std::array<double, 2> &elbow) noexcept
{
  return elbow[1] == -1.0 || elbow[1] == 1.0;
}

/**
 * Determines whether the given array represents a valid homogeneous transformation
 * matrix.
 *
 * @param[in] transform 4x4 matrix in column-major format.
 *
 * @return True if the array represents a homogeneous transformation matrix, otherwise
 * false.
 */
inline bool isHomogeneousTransformation(const std::array<double, 16> &transform) noexcept
{
  constexpr double kOrthonormalThreshold = 1e-5;

  if (transform[3] != 0.0 || transform[7] != 0.0 || transform[11] != 0.0 || transform[15] != 1.0)
  {
    return false;
  }
  for (size_t j = 0; j < 3; ++j)
  {  // i..column
    if (std::abs(std::sqrt(std::pow(transform[j * 4 + 0], 2) + std::pow(transform[j * 4 + 1], 2) +
                           std::pow(transform[j * 4 + 2], 2)) -
                 1.0) > kOrthonormalThreshold)
    {
      return false;
    }
  }
  for (size_t i = 0; i < 3; ++i)
  {  // j..row
    if (std::abs(std::sqrt(std::pow(transform[0 * 4 + i], 2) + std::pow(transform[1 * 4 + i], 2) +
                           std::pow(transform[2 * 4 + i], 2)) -
                 1.0) > kOrthonormalThreshold)
    {
      return false;
    }
  }
  return true;
}

/**
 * Checks if all elements of an array of the size N have a finite value
 *
 * @tparam N the size of the array
 * @param array the array to be checked
 */
template <size_t N>
inline void checkFinite(const std::array<double, N> &array)
{
  if (!std::all_of(array.begin(), array.end(), [](double array_element) { return std::isfinite(array_element); }))
  {
    throw std::invalid_argument("Commanding value is infinite or NaN.");
  }
}

/**
 * Checks if all elements of the transformation matrix are finite and if it is a
 * homogeneous transformation
 *
 * @param transform the transformation matrix to check
 */
inline void checkMatrix(const std::array<double, 16> &transform)
{
  checkFinite(transform);

  if (!isHomogeneousTransformation(transform))
  {
    error_message("control_tools: checkMatrix: !isHomogeneousTransformation");
    throw -1;
  }
}

/**
 * Checks if all elements of the elbow vector are finite and if the elbow configuration is
 * valid
 *
 * @param elbow the elbow vector to check
 */
inline void checkElbow(const std::array<double, 2> &elbow)
{
  checkFinite(elbow);
  if (!isValidElbow(elbow))
  {
    throw std::invalid_argument(
        "Invalid elbow configuration given! Only +1 or -1 are allowed for the sign of "
        "the 4th "
        "joint.");
  }
}

}  // namespace controller
