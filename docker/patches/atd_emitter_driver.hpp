#pragma once

#include "atd_emitter_split.hpp"
#include <librealsense2/rs.hpp>
#include <functional>
#include <stdexcept>

namespace realsense2_camera
{
using CameraSplit = EmitterSplit<rs2::frame>;

inline void checkSplitProfiles(const rs2::sensor& sensor, const std::vector<rs2::stream_profile>& profiles)
{
    if (!sensor.supports(RS2_OPTION_EMITTER_ON_OFF) || sensor.get_option(RS2_OPTION_EMITTER_ON_OFF) != 1.f)
        throw std::runtime_error("ATD: D455 emitter_on_off not active; refusing unsplit output");
    unsigned mask = 0;
    int fps = 0;
    for (const auto& profile : profiles)
    {
        if (profile.stream_type() == RS2_STREAM_DEPTH && profile.format() == RS2_FORMAT_Z16)
            mask |= 4;
        else if (profile.stream_type() == RS2_STREAM_INFRARED && profile.format() == RS2_FORMAT_Y8 &&
                 (profile.stream_index() == 1 || profile.stream_index() == 2))
            mask |= profile.stream_index();
        else continue;
        if (fps && profile.fps() != fps)
            throw std::runtime_error("ATD: alternating streams must use identical FPS");
        fps = profile.fps();
    }
    if (mask != 7)
        throw std::runtime_error("ATD: alternating capture requires Y8 infra1 + infra2 and Z16 depth");
}

inline int64_t emitterField(const rs2::frame& frame, rs2_frame_metadata_value field)
{
    try
    {
        if (frame.supports_frame_metadata(field)) return frame.get_frame_metadata(field);
    }
    catch (const rs2::error&) {}
    return -1;
}

template<class Send>
void splitEmitterFrame(CameraSplit& split, rs2::frame frame, Send& send)
{
    const auto profile = frame.get_profile();
    const auto type = profile.stream_type();
    if (type != RS2_STREAM_INFRARED && type != RS2_STREAM_DEPTH)
    {
        send(std::move(frame));
        return;
    }
    if (type == RS2_STREAM_INFRARED && profile.stream_index() != 1 && profile.stream_index() != 2)
        return;
    const auto stream = type == RS2_STREAM_DEPTH ? CameraSplit::Depth :
                        profile.stream_index() == 1 ? CameraSplit::Left : CameraSplit::Right;
    const auto id = emitterField(frame, RS2_FRAME_METADATA_FRAME_COUNTER);
    const auto mode = emitterField(frame, RS2_FRAME_METADATA_FRAME_EMITTER_MODE);
    EmitterEvidence evidence;
    if (stream != CameraSplit::Right && id >= 0 && (mode == 0 || mode == 1))
    {
        const auto video = frame.as<rs2::video_frame>();
        if (video && profile.format() == (stream == CameraSplit::Depth ? RS2_FORMAT_Z16 : RS2_FORMAT_Y8))
            evidence = EmitterEvidence::measure(static_cast<const uint8_t*>(video.get_data()),
                video.get_width(), video.get_height(), video.get_stride_in_bytes(), stream == CameraSplit::Depth);
    }
    split.push(stream, id, mode, std::move(frame), evidence, std::ref(send));
}

template<class Status>
void reportEmitter(Status& status, const CameraSplit::Stats& s)
{
    status.add("emitter_history", s.history);
    status.add("emitter_last", s.last);
    status.add("emitter_off", s.off);
    status.add("emitter_on", s.on);
    status.add("emitter_unknown", s.unknown);
    status.add("emitter_missing_id", s.missing_id);
    status.add("emitter_unknown_left", s.unknown_mode[CameraSplit::Left]);
    status.add("emitter_unknown_right", s.unknown_mode[CameraSplit::Right]);
    status.add("emitter_unknown_depth", s.unknown_mode[CameraSplit::Depth]);
    status.add("emitter_mismatch", s.mismatch);
    status.add("emitter_incomplete", s.incomplete);
    status.add("emitter_gaps", s.gaps);
    status.add("emitter_late", s.late);
    status.add("emitter_checks", s.checks);
    status.add("emitter_repeats", s.repeats);
    status.add("emitter_stereo", s.stereo);
    status.add("emitter_depth", s.depth);
    for (int i = 0; i < 2; ++i)
    {
        const std::string prefix = i ? "emitter_on_" : "emitter_off_";
        status.add(prefix + "ir_sum", s.ir[i].sum);
        status.add(prefix + "ir_samples", s.ir[i].samples);
        status.add(prefix + "valid_sum", s.valid[i].sum);
        status.add(prefix + "valid_samples", s.valid[i].samples);
    }
}
}
