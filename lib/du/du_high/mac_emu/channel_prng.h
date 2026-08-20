// SPDX-FileCopyrightText: Copyright (C) 2021-2026 Software Radio Systems Limited
// SPDX-License-Identifier: BSD-3-Clause-Open-MPI
// Portions of this file may implement 3GPP specifications, which may be subject to additional licensing requirements.

#pragma once

#include <cmath>
#include <complex>
#include <cstdint>

namespace ocudu::odu::channel_prng {

/// \brief The channel model's one xorshift core, shared by every draw the emulation makes.
///
/// One deliberate subtlety lives here: TWO uniform mappings exist, and they are not interchangeable. The error
/// and DTX draws scale the full 32-bit state; the fading and shadowing draws use the top 24 bits (a float
/// mantissa holds no more). Each call site froze its mapping when its first experiments were published, so
/// consolidating them into one mapping would silently re-deal every recorded realization. Byte-identical math,
/// one place to say so.
inline uint32_t next_u32(uint32_t& state)
{
  state ^= state << 13U;
  state ^= state >> 17U;
  state ^= state << 5U;
  return state;
}

/// Uniform in [0, 1) from the full 32-bit state: the error-draw and DTX-noise convention.
inline float next_uniform_q32(uint32_t& state)
{
  return static_cast<float>(next_u32(state)) * (1.0F / 4294967296.0F);
}

/// Uniform in [0, 1) from the top 24 bits: the fading and shadowing convention.
inline float next_uniform_q24(uint32_t& state)
{
  return static_cast<float>(next_u32(state) >> 8) * (1.0F / 16777216.0F);
}

/// \brief One draw of a unit-power complex Gaussian (Rayleigh envelope), on the q24 convention.
///
/// |g|^2 = -ln(u) is exponential with mean one, so the draw already carries unit mean power -- no further
/// scaling, or the fading would quietly eat half the link budget (it did once, and the normalization test
/// caught it).
inline std::complex<float> next_cgauss(uint32_t& state)
{
  // Box-Muller in polar form. The clamp keeps log() off exact zero.
  const float u1 = std::max(next_uniform_q24(state), 1e-7F);
  const float u2 = next_uniform_q24(state);
  const float r  = std::sqrt(-std::log(u1));
  return {r * std::cos(2.0F * float(M_PI) * u2), r * std::sin(2.0F * float(M_PI) * u2)};
}

} // namespace ocudu::odu::channel_prng
