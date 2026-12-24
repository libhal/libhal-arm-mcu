// Copyright 2026 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/// @cond INTERNAL

export module hal.arm_mcu.stm32f1:claim;

import std;

import hal;
import hal.arm_mcu.cortex_m;

namespace hal::stm32f1::inline v2 {
/**
 * @brief Claim a resource for one driver, if no driver has claimed it yet
 *
 * Safe to call from any context: interrupts are masked between reading the
 * bit and setting it, so two claims can't both succeed.
 *
 * @pre `p_index` is less than `N`.
 *
 * @param p_claimed - one bit per resource, 1 while a driver has claimed it
 * @param p_index - the resource's bit
 * @return true - the caller now holds the claim
 * @return false - another driver already held it. Nothing changed.
 */
template<std::size_t N>
[[nodiscard]] bool try_claim(std::bitset<N>& p_claimed,
                             std::size_t p_index) noexcept
{
  hal::cortex_m::interrupt_mask_guard const masked;
  bool const already_claimed = p_claimed[p_index];
  p_claimed[p_index] = true;
  return not already_claimed;
}

/**
 * @brief Claim a resource for one driver, or throw if it's already claimed
 *
 * @pre `p_index` is less than `N`.
 *
 * @param p_claimed - one bit per resource, 1 while a driver has claimed it
 * @param p_index - the resource's bit
 * @param p_instance - the object to report in the exception
 * @throws hal::device_or_resource_busy - if the resource is claimed
 */
template<std::size_t N>
void claim_or_throw(std::bitset<N>& p_claimed,
                    std::size_t p_index,
                    void const* p_instance)
{
  // Thrown after try_claim() unmasks interrupts, so unwinding doesn't have to
  if (not try_claim(p_claimed, p_index)) {
    throw hal::device_or_resource_busy(p_instance);
  }
}
}  // namespace hal::stm32f1::inline v2

/// @endcond
