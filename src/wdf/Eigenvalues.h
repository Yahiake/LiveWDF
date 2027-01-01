#pragma once

#include <complex>
#include <cstddef>
#include <limits>
#include <vector>

namespace wdf {

using Complex = std::complex<double>;

// Setup only, never in the audio loop.
std::vector<Complex> eigenvalues(std::vector<double> matrix, int n);
/// x = (zI - A)^-1 b, where A has `below` diagonals under the main one and `b` may have several columns.
std::vector<Complex> resolvent(const std::vector<double>& a, const std::vector<double>& b, size_t n, Complex z,
                               size_t below = std::numeric_limits<int>::max());

}  // namespace wdf
