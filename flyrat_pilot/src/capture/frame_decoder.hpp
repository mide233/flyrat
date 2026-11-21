// SPDX-License-Identifier: MIT
//
// MJPEG frame decoder for the pilot.
//
// A side-by-side MJPEG frame becomes one FramePacket with left/right views.
// Decoding prefers the Rockchip MPP hardware decoder and falls back to
// cv::imdecode; after ten consecutive MPP failures it stays on the CPU path.
#pragma once

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "core/frame_buffer.hpp"
#include "flyrat/hardware/mpp_jpeg_decoder.hpp"

namespace flyrat::pilot {

class FrameDecoder {
public:
    // `mode` is the --decode value: "mpp" enables the hardware decoder, any
    // other value (validated as "cpu" by the option parser) keeps it off.
    FrameDecoder(int width, int height, const std::string& mode);

    bool hardware_enabled() const { return hardware_decode_; }
    std::string last_error() const { return mpp_decoder_.lastError(); }
    void stop() { mpp_decoder_.stop(); }

    std::uint64_t errors() const { return decode_errors_; }
    std::uint64_t fallbacks() const { return decode_fallbacks_; }

    void decode_and_push(const std::vector<std::uint8_t>& jpeg,
        std::uint64_t sequence, double stamp_s, FrameBuffer& frame_buffer);

private:
    int width_;
    int height_;
    flyrat::hardware::MppJpegDecoder mpp_decoder_;
    std::atomic<bool> hardware_decode_ { false };
    std::atomic<std::uint64_t> decode_errors_ { 0 };
    std::atomic<std::uint64_t> decode_fallbacks_ { 0 };
    int consecutive_failures_ = 0;
};

} // namespace flyrat::pilot
