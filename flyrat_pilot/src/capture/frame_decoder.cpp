// SPDX-License-Identifier: MIT
//
// MJPEG frame decoder. See frame_decoder.hpp.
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
            const int half = decoded.width / 2;
            packet.storage = std::make_shared<std::vector<std::uint8_t>>(
                std::move(decoded.luma));
            packet.left = cv::Mat(decoded.height, half, CV_8UC1,
                packet.storage->data(), decoded.stride);
            packet.right = cv::Mat(decoded.height, half, CV_8UC1,
                packet.storage->data() + half, decoded.stride);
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
    const int half = image.cols / 2;
    packet.owner = image;
    packet.left = image.colRange(0, half);
    packet.right = image.colRange(half, image.cols);
    packet.stamp_s = stamp_s;
    packet.sequence = sequence;
    packet.decoded_at = Clock::now();
    packet.decode_ms = std::chrono::duration<double, std::milli>(
        packet.decoded_at - decode_start)
                           .count();
    frame_buffer.push(std::move(packet));
}

} // namespace flyrat::pilot
