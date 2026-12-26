// SPDX-License-Identifier: MIT
//
// Latest-frame handoff. See frame_buffer.hpp.
#include "core/frame_buffer.hpp"

namespace flyrat::pilot {

void FrameBuffer::push(FramePacket packet)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = std::move(packet);
        ++received_;
    }
    cv_.notify_all();
}

std::optional<FramePacket> FrameBuffer::takeLatest()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!latest_) {
        return std::nullopt;
    }
    auto packet = std::move(*latest_);
    latest_.reset();
    return packet;
}

std::optional<FramePacket> FrameBuffer::waitTakeLatest(
    std::chrono::milliseconds timeout)
{
    std::unique_lock<std::mutex> lock(mutex_);
    if (!cv_.wait_for(lock, timeout, [&] { return latest_.has_value(); })) {
        return std::nullopt;
    }
    auto packet = std::move(*latest_);
    latest_.reset();
    return packet;
}

std::uint64_t FrameBuffer::received() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return received_;
}

} // namespace flyrat::pilot
