// SPDX-License-Identifier: MIT
//
// Flight-controller link: builds the MSP transport and wires the IMU, RC,
// status and attitude callbacks into the pipeline state.
#pragma once

#include <memory>

#include "flyrat/msp_interact.hpp"

namespace flyrat::pilot {

class BagWriter;
class ClockMapper;
class ControlSnapshot;
class ImuBuffer;
class PoseStream;
struct ImuIntrinsicsConfig;
struct Options;

struct MspLinkContext {
    const Options* options = nullptr;
    const ClockMapper* clock = nullptr;
    const ImuIntrinsicsConfig* intrinsics = nullptr;
    ImuBuffer* imu_buffer = nullptr;
    BagWriter* bag = nullptr;
    ControlSnapshot* control = nullptr;
    // Optional pose/sensor telemetry link; null when monitoring is off.
    PoseStream* telemetry = nullptr;
};

// The returned object is not started; the caller starts it once the capture
// source is ready.
std::unique_ptr<flyrat::MspInteract> make_msp_link(const MspLinkContext& context);

} // namespace flyrat::pilot
