// SPDX-License-Identifier: MIT
//
// MJPEG frame decoder for the pilot.
//
// A monocular MJPEG frame becomes one FramePacket with a grayscale view.
// Decoding prefers the Rockchip MPP hardware decoder (direct Y-plane output)
// and falls back to cv::imdecode; after ten consecutive MPP failures it stays
// on the CPU path.
#include "capture/frame_decoder.hpp"

#include <chrono>
#include <iostream>
#include <memory>

#include <opencv2/imgcodecs.hpp>

namespace flyrat::pilot {

namespace {
using Clock = std::chrono::steady_clock;
}

FrameDecoder::FrameDecoder(int width, int height, const std::string& mode)
    : width_(width)
    , height_(height)
{
    if (mode == "mpp") {
        hardware_decode_ = mpp_decoder_.start();
        if (hardware_decode_) {
            std::cerr << "flyrat_pilot: MPP JPEG decode enabled\n";
        } else {
            std::cerr << "flyrat_pilot: MPP JPEG decode unavailable ("
                      << mpp_decoder_.lastError()
                      << "), falling back to cv::imdecode\n";
        }
    }
}

void FrameDecoder::decode_and_push(const std::vector<std::uint8_t>& jpeg,
    std::uint64_t sequence, double stamp_s, FrameBuffer& frame_buffer)
{
    const auto decode_start = Clock::now();
    if (hardware_decode_) {
        flyrat::hardware::DecodedJpeg decoded;
        if (mpp_decoder_.decode(jpeg.data(), jpeg.size(), decoded)
            && decoded.width == width_ && decoded.height == height_
            && decoded.stride >= decoded.width
            && decoded.luma.size()
                >= static_cast<std::size_t>(decoded.stride)
                    * static_cast<std::size_t>(decoded.height)) {
            FramePacket packet;
            packet.storage = std::make_shared<std::vector<std::uint8_t>>(
                std::move(decoded.luma));
            packet.image = cv::Mat(decoded.height, decoded.width, CV_8UC1,
                packet.storage->data(), decoded.stride);
            packet.stamp_s = stamp_s;
            packet.sequence = sequence;
            packet.decoded_at = Clock::now();
            packet.decode_ms = std::chrono::duration<double, std::milli>(
                packet.decoded_at - decode_start)
                                   .count();
            frame_buffer.push(std::move(packet));
            consecutive_failures_ = 0;
            return;
        }

        ++decode_fallbacks_;
        ++consecutive_failures_;
        if (consecutive_failures_ >= 10) {
            hardware_decode_ = false;
            std::cerr << "flyrat_pilot: MPP decode failed "
                      << consecutive_failures_
                      << " frames in a row, using cv::imdecode\n";
        }
    }

    cv::Mat encoded(1, static_cast<int>(jpeg.size()), CV_8UC1,
        const_cast<std::uint8_t*>(jpeg.data()));
    cv::Mat image = cv::imdecode(encoded, cv::IMREAD_GRAYSCALE);
    if (image.empty() || image.cols != width_ || image.rows != height_) {
        ++decode_errors_;
        return;
    }

    FramePacket packet;
    packet.owner = image;
    packet.image = image;
    packet.stamp_s = stamp_s;
    packet.sequence = sequence;
    packet.decoded_at = Clock::now();
    packet.decode_ms = std::chrono::duration<double, std::milli>(
        packet.decoded_at - decode_start)
                           .count();
    frame_buffer.push(std::move(packet));
}

} // namespace flyrat::pilot
