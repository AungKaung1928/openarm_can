// Copyright 2025 Enactic, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>

#include <openarm/damiao_motor/dm_motor.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>

using namespace openarm::damiao_motor;

namespace {
int n_failures = 0;

void check(bool condition, const char* message) {
    if (!condition) {
        std::printf("FAILED: %s\n", message);
        n_failures++;
    }
}

template <typename Function>
bool throws_invalid_argument(Function function) {
    try {
        function();
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}
}  // namespace

int main() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const Motor motor(MotorType::DM8009, 0x01, 0x11);

    // A zero MIT command is encoded at the middle of each range.
    const CANPacket packet =
        CanPacketEncoder::create_mit_control_command(motor, MITParam{0.0, 0.0, 0.0, 0.0, 0.0});
    const unsigned tau_uint = ((packet.data[6] & 0xFU) << 8) | packet.data[7];
    check(packet.data.size() == 8, "MIT command has 8 bytes");
    check(tau_uint == 2047, "zero torque is encoded at the middle of the range");

    // NaN must not be encoded as the lower limit (-tMax, -vMax, -pMax).
    check(throws_invalid_argument([&] {
              CanPacketEncoder::create_mit_control_command(motor,
                                                           MITParam{0.0, 0.0, 0.0, 0.0, nan});
          }),
          "MIT command rejects NaN tau");
    check(throws_invalid_argument([&] {
              CanPacketEncoder::create_mit_control_command(motor,
                                                           MITParam{30.0, 1.0, nan, 0.0, 0.0});
          }),
          "MIT command rejects NaN q");
    check(throws_invalid_argument([&] {
              CanPacketEncoder::create_mit_control_command(motor,
                                                           MITParam{0.0, 1.0, 0.0, nan, 0.0});
          }),
          "MIT command rejects NaN dq");
    check(throws_invalid_argument([&] {
              CanPacketEncoder::create_posvel_control_command(motor, PosVelParam{nan, 1.0});
          }),
          "position-velocity command rejects NaN q");
    check(throws_invalid_argument(
              [&] { CanPacketEncoder::create_vel_control_command(motor, VelParam{nan}); }),
          "velocity command rejects NaN dq");
    check(throws_invalid_argument([&] {
              CanPacketEncoder::create_posforce_control_command(motor,
                                                                PosForceParam{nan, 1.0, 0.5});
          }),
          "position-force command rejects NaN q");

    // Out-of-range values, including infinity, are still clamped.
    const CANPacket clamped = CanPacketEncoder::create_mit_control_command(
        motor, MITParam{0.0, 0.0, 0.0, 0.0, std::numeric_limits<double>::infinity()});
    check((((clamped.data[6] & 0xFU) << 8) | clamped.data[7]) == 4095,
          "infinite torque is clamped to the upper limit");

    return n_failures == 0 ? 0 : 1;
}
