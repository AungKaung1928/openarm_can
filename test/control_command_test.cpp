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
#include <openarm/damiao_motor/dm_motor.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm/damiao_motor/dm_motor_control.hpp>
#include <stdexcept>

using namespace openarm::damiao_motor;

namespace {
int n_failures = 0;

void check(bool condition, const char* message) {
    if (!condition) {
        std::printf("FAILED: %s\n", message);
        n_failures++;
    }
}

unsigned mit_tau_uint(const CANPacket& packet) {
    return ((packet.data[6] & 0xFU) << 8) | packet.data[7];
}

bool mit_throws(const Motor& motor, const MITParam& param) {
    try {
        CanPacketEncoder::create_mit_control_command(motor, param);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

bool posvel_throws(const Motor& motor, const PosVelParam& param) {
    try {
        CanPacketEncoder::create_posvel_control_command(motor, param);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

bool vel_throws(const Motor& motor, const VelParam& param) {
    try {
        CanPacketEncoder::create_vel_control_command(motor, param);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}

bool posforce_throws(const Motor& motor, const PosForceParam& param) {
    try {
        CanPacketEncoder::create_posforce_control_command(motor, param);
    } catch (const std::invalid_argument&) {
        return true;
    }
    return false;
}
}  // namespace

int main() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    const Motor motor(MotorType::DM8009, 0x01, 0x11);

    // MITParam is {kp, kd, q, dq, tau}.
    const MITParam zero{0.0, 0.0, 0.0, 0.0, 0.0};
    const CANPacket packet = CanPacketEncoder::create_mit_control_command(motor, zero);
    check(packet.data.size() == 8, "MIT command has 8 bytes");
    check(mit_tau_uint(packet) == 2047, "zero torque is encoded at the middle of the range");

    // NaN must not be encoded as the lower limit (-tMax, -pMax, -vMax).
    check(mit_throws(motor, MITParam{0.0, 0.0, 0.0, 0.0, nan}), "MIT command rejects NaN tau");
    check(mit_throws(motor, MITParam{30.0, 1.0, nan, 0.0, 0.0}), "MIT command rejects NaN q");
    check(mit_throws(motor, MITParam{0.0, 1.0, 0.0, nan, 0.0}), "MIT command rejects NaN dq");
    check(posvel_throws(motor, PosVelParam{nan, 1.0}), "position-velocity command rejects NaN q");
    check(vel_throws(motor, VelParam{nan}), "velocity command rejects NaN dq");
    check(posforce_throws(motor, PosForceParam{nan, 1.0, 0.5}),
          "position-force command rejects NaN q");

    // Out-of-range values, including infinity, are still clamped.
    check(!mit_throws(motor, MITParam{0.0, 0.0, 0.0, 0.0, inf}), "MIT command accepts infinity");
    const MITParam inf_tau{0.0, 0.0, 0.0, 0.0, inf};
    const CANPacket clamped = CanPacketEncoder::create_mit_control_command(motor, inf_tau);
    check(mit_tau_uint(clamped) == 4095, "infinite torque is clamped to the upper limit");

    return n_failures == 0 ? 0 : 1;
}
