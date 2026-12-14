#pragma once

#include <array>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <string>
#include <utility>

namespace realsense2_camera
{
// Sample the two phases before selection. A texture difference is a clue, not
// a measurement of the projector state. No image is allocated or retained here.
struct EmitterEvidence
{
    uint64_t samples = 0, sum = 0;
    void add(const EmitterEvidence& other)
    {
        samples += other.samples;
        sum += other.sum;
    }
    static EmitterEvidence measure(const uint8_t* data, int width, int height, int stride, bool depth)
    {
        EmitterEvidence e;
        if (!data || width < 2 || stride < width * (depth ? 2 : 1)) return e;
        for (int y = 4; y < height; y += 16)
        {
            const auto* row = data + y * stride;
            for (int x = 4; x + 1 < width; x += 16)
            {
                if (depth)
                {
                    uint16_t z;
                    std::memcpy(&z, row + 2*x, sizeof(z));
                    e.sum += z != 0;
                }
                else
                {
                    const int delta = int(row[x]) - int(row[x+1]);
                    e.sum += delta < 0 ? -delta : delta;
                }
                ++e.samples;
            }
        }
        return e;
    }
};

// One instance per open of the stereo module. Slots hold SDK handles, not pixels.
// A frame counter must be from the device, never a locally generated sequence.
template<class Frame>
class EmitterSplit
{
public:
    enum Stream { Left, Right, Depth };
    struct Stats
    {
        uint64_t off = 0, on = 0, unknown = 0, mismatch = 0, incomplete = 0;
        uint64_t gaps = 0, late = 0, checks = 0, repeats = 0, stereo = 0, depth = 0;
        uint64_t missing_id = 0;
        std::array<uint64_t, 3> unknown_mode{};
        int64_t last = -1;
        std::string history;
        EmitterEvidence ir[2], valid[2];
    };

    Stats snapshot() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

    template<class Send>
    void push(Stream stream, int64_t counter, int64_t mode, Frame frame,
              EmitterEvidence evidence, Send send)
    {
        std::array<Frame, 3> output{};
        {
            std::lock_guard<std::mutex> lock(mutex_);
            const bool unknown_mode = mode != 0 && mode != 1;
            if (unknown_mode) ++stats_.unknown_mode[stream];
            if (counter < 0 || unknown_mode) ++stats_.unknown;
            if (counter < 0)
            {
                ++stats_.missing_id;
                return;
            }
            if (counter <= stats_.last)
            {
                ++stats_.late;
                return;
            }
            auto& slot = slots_[counter % slots_.size()];
            if (slot.id > counter)
            {
                ++stats_.late;
                return;
            }
            if (slot.id != counter)
            {
                if (slot.mask) ++stats_.incomplete;
                slot = Slot{};
                slot.id = counter;
            }
            if (slot.mask & (1u << stream))
            {
                ++stats_.late;
                slot.bad = true;
            }
            if (unknown_mode) slot.bad = true;
            if (slot.mask && slot.mode != mode) slot.conflict = true;
            slot.mode = mode;
            slot.mask |= 1u << stream;
            slot.frames[stream] = std::move(frame);
            slot.evidence[stream] = evidence;
            if (slot.mask != 7) return;

            const bool adjacent = stats_.last >= 0 && counter - stats_.last == 1;
            if (!adjacent && stats_.last >= 0)
            {
                stats_.gaps += counter - stats_.last - 1;
                mark('-');
            }
            stats_.last = counter;
            for (auto& older : slots_)
                if (older.mask && older.id < counter)
                {
                    ++stats_.incomplete;
                    older = Slot{};
                }
            const int previous = previous_;
            previous_ = -1;
            if (slot.bad || slot.conflict)
            {
                if (!slot.bad) ++stats_.mismatch;
                mark(slot.bad ? '?' : 'X');
                slot = Slot{};
                return;
            }

            previous_ = static_cast<int>(mode);
            mark(mode ? '1' : '0');
            if (mode) ++stats_.on; else ++stats_.off;
            stats_.ir[mode].add(slot.evidence[Left]);
            stats_.valid[mode].add(slot.evidence[Depth]);
            const bool check = adjacent && previous >= 0;
            if (check) ++stats_.checks;
            if (check && previous == mode) ++stats_.repeats;
            // Require a confirmed transition after startup or loss of continuity.
            if (check && previous != mode)
            {
                if (mode) ++stats_.depth; else ++stats_.stereo;
                output = std::move(slot.frames);
            }
            slot = Slot{};
        }
        // Never call ROS while holding the diagnostic snapshot lock.
        if (output[Depth])
        {
            if (mode) send(std::move(output[Depth]));
            else
            {
                send(std::move(output[Left]));
                send(std::move(output[Right]));
            }
        }
    }

private:
    void mark(char c)
    {
        if (stats_.history.size() == 32) stats_.history.erase(0, 1);
        stats_.history.push_back(c);
    }
    struct Slot
    {
        int64_t id = -1, mode = -1;
        unsigned mask = 0;
        bool bad = false, conflict = false;
        std::array<Frame, 3> frames{};
        std::array<EmitterEvidence, 3> evidence{};
    };
    std::array<Slot, 3> slots_{};
    int previous_ = -1;
    mutable std::mutex mutex_;
    Stats stats_;
};
}
