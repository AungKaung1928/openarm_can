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
}  // namespace

int main() {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    // MITParam is {kp, kd, q, dq, tau}.
    check(!has_nan(MITParam{30.0, 1.0, 0.5, 0.0, 0.0}), "finite MIT command has no NaN");
    check(has_nan(MITParam{nan, 1.0, 0.5, 0.0, 0.0}), "NaN kp is detected");
    check(has_nan(MITParam{30.0, nan, 0.5, 0.0, 0.0}), "NaN kd is detected");
    check(has_nan(MITParam{30.0, 1.0, nan, 0.0, 0.0}), "NaN q is detected");
    check(has_nan(MITParam{30.0, 1.0, 0.5, nan, 0.0}), "NaN dq is detected");
    check(has_nan(MITParam{30.0, 1.0, 0.5, 0.0, nan}), "NaN tau is detected");

    // Out-of-range values, including infinity, are clamped by the encoder.
    check(!has_nan(MITParam{30.0, 1.0, 0.5, 0.0, inf}), "infinity is not NaN");

    check(!has_nan(PosVelParam{0.5, 1.0}), "finite position-velocity command has no NaN");
    check(has_nan(PosVelParam{nan, 1.0}), "NaN position is detected");
    check(has_nan(PosVelParam{0.5, nan}), "NaN velocity is detected");

    check(!has_nan(VelParam{1.0}), "finite velocity command has no NaN");
    check(has_nan(VelParam{nan}), "NaN velocity command is detected");

    check(!has_nan(PosForceParam{0.5, 1.0, 0.5}), "finite position-force command has no NaN");
    check(has_nan(PosForceParam{nan, 1.0, 0.5}), "NaN position-force position is detected");
    check(has_nan(PosForceParam{0.5, nan, 0.5}), "NaN speed limit is detected");
    check(has_nan(PosForceParam{0.5, 1.0, nan}), "NaN current limit is detected");

    return n_failures == 0 ? 0 : 1;
}
