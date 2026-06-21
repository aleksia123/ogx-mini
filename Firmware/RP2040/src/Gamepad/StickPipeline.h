#ifndef _STICK_PIPELINE_H_
#define _STICK_PIPELINE_H_

//==============================================================================
//  StickPipeline (v2 - Clean & Safe)  -  per-stick transform layer
//------------------------------------------------------------------------------
//  Features:
//  * Static-init safe: Constructor is free of hardware-timer calls.
//  * Lazy-init (started_ flag): Prevents a 16ms delta-time shock on first input.
//  * Symmetric int16 mapping: Correctly scales negatives against 32768.
//  * Vector-based settle: Shared 2D state machine fixes diagonal-aim kinks.
//==============================================================================

#include <cstdint>
#include <cmath>
#include <utility>
#include "pico/time.h"
#include "Gamepad/Range.h"

//==============================================================================
//  CONFIG  -  edit, rebuild, flash.
//==============================================================================
namespace StickPipelineCfg
{
    //--- master switches ------------------------------------------------------
    static constexpr bool RC_RIGHT     = true;   // RC lead filter on aim stick
    static constexpr bool RC_LEFT      = false;  // RC on movement stick
    static constexpr bool SETTLE_RIGHT = true;   // settle assist on aim stick
    static constexpr bool SETTLE_LEFT  = false;  // settle on movement stick

    //--- RC lead filter -------------------------------------------------------
    static constexpr int   RC_STRENGTH      = 10;
    static constexpr float RC_GAIN_PER_STEP = 0.035f;   // overshoot per step
    static constexpr float RC_BASE_MS       = 8.0f;     // lead time constant base
    static constexpr float RC_PER_STEP_MS   = 2.0f;     // +ms per strength step
    static constexpr float RC_TAU_FAST_MS   = 2.5f;     // pre-smooth (low vibration)

    //--- settle assist (friction-favoring vector version) --------------------
    static constexpr float SETTLE_MOVE_ENTER = 0.020f;  // -> "moving" (passthrough)
    static constexpr float SETTLE_MOVE_EXIT  = 0.010f;  // -> "settling" (damp)
    static constexpr float SETTLE_TAU_MS     = 60.0f;   // damp time const while settling

    //--- timing clamps (ms) ---------------------------------------------------
    static constexpr float DT_MIN_MS = 0.2f;
    static constexpr float DT_MAX_MS = 16.0f;
}

//------------------------------------------------------------------------------
//  helpers
//------------------------------------------------------------------------------
namespace StickPipelineDetail
{
    static constexpr float POS_SCALE = 32767.0f;
    static constexpr float NEG_SCALE = 32768.0f;

    static inline float to_norm(int16_t v)
    {
        return static_cast<float>(v) / (v < 0 ? NEG_SCALE : POS_SCALE);
    }

    static inline int16_t to_int16(float v)
    {
        if (v >  1.0f) v =  1.0f;
        if (v < -1.0f) v = -1.0f;
        const float scale = (v < 0.0f) ? NEG_SCALE : POS_SCALE;
        return static_cast<int16_t>(lroundf(v * scale));
    }

    static inline float lp_alpha(float tau_ms, float dt_ms)
    {
        return dt_ms / (tau_ms + dt_ms);
    }
}

//==============================================================================
//  RC lead filter, single axis (normalised float)
//==============================================================================
class PipeRCAxis
{
public:
    inline float process(float in, float dt_ms, float gain, float rc_ms, float tau_fast_ms)
    {
        if (!init_) { fast_ = slow_ = in; init_ = true; return in; }

        const float a_fast = (tau_fast_ms > 0.0f)
            ? StickPipelineDetail::lp_alpha(tau_fast_ms, dt_ms)
            : 1.0f;
        const float a_slow = StickPipelineDetail::lp_alpha(rc_ms, dt_ms);

        fast_ += a_fast * (in    - fast_);
        slow_ += a_slow * (fast_ - slow_);

        float out = fast_ + gain * (fast_ - slow_);
        if (out >  1.0f) out =  1.0f;
        if (out < -1.0f) out = -1.0f;
        return out;
    }
    inline void reset() { init_ = false; fast_ = slow_ = 0.0f; }
private:
    float fast_ = 0.0f, slow_ = 0.0f;
    bool  init_ = false;
};

//==============================================================================
//  Settle assist, VECTOR version (Shared 2D state machine)
//==============================================================================
class PipeSettleVector
{
public:
    inline std::pair<float, float> process(float ix, float iy, float dt_ms)
    {
        if (!init_)
        {
            prev_x_ = ix; prev_y_ = iy;
            lp_x_   = ix; lp_y_   = iy;
            init_   = true;
            return { ix, iy };
        }

        const float dx = ix - prev_x_;
        const float dy = iy - prev_y_;
        const float total_motion = std::sqrt(dx * dx + dy * dy);
        prev_x_ = ix; prev_y_ = iy;

        if (moving_) { if (total_motion < StickPipelineCfg::SETTLE_MOVE_EXIT)  moving_ = false; }
        else         { if (total_motion >= StickPipelineCfg::SETTLE_MOVE_ENTER) moving_ = true;  }

        if (moving_ || StickPipelineCfg::SETTLE_TAU_MS <= 0.0f)
        {
            lp_x_ = ix; lp_y_ = iy;
            return { ix, iy };
        }

        const float a = StickPipelineDetail::lp_alpha(StickPipelineCfg::SETTLE_TAU_MS, dt_ms);
        lp_x_ += a * (ix - lp_x_);
        lp_y_ += a * (iy - lp_y_);
        return { lp_x_, lp_y_ };
    }
    inline void reset()
    {
        init_ = false; moving_ = false;
        prev_x_ = prev_y_ = 0.0f;
        lp_x_   = lp_y_   = 0.0f;
    }
private:
    float prev_x_ = 0.0f, prev_y_ = 0.0f;
    float lp_x_   = 0.0f, lp_y_   = 0.0f;
    bool  init_   = false, moving_ = false;
};

//==============================================================================
//  StickPipeline  -  The combined controller pipeline
//==============================================================================
class StickPipeline
{
public:
    struct Preset { bool rc_enabled; bool settle_enabled; int rc_strength; };

    static constexpr Preset right_preset()
    {
        return { StickPipelineCfg::RC_RIGHT, StickPipelineCfg::SETTLE_RIGHT, StickPipelineCfg::RC_STRENGTH };
    }
    static constexpr Preset left_preset()
    {
        return { StickPipelineCfg::RC_LEFT, StickPipelineCfg::SETTLE_LEFT, StickPipelineCfg::RC_STRENGTH };
    }

    explicit StickPipeline(Preset p)
    : rc_en_(p.rc_enabled && p.rc_strength > 0),
      settle_en_(p.settle_enabled)
    {
        gain_     = p.rc_strength * StickPipelineCfg::RC_GAIN_PER_STEP;
        rc_ms_    = StickPipelineCfg::RC_BASE_MS + p.rc_strength * StickPipelineCfg::RC_PER_STEP_MS;
        tau_fast_ = StickPipelineCfg::RC_TAU_FAST_MS;
    }

    inline std::pair<int16_t, int16_t> process(int16_t ix, int16_t iy)
    {
        if (!rc_en_ && !settle_en_) return { ix, iy };

        const float dt = measure_dt_ms();

        float x = StickPipelineDetail::to_norm(ix);
        float y = StickPipelineDetail::to_norm(iy);

        if (rc_en_)
        {
            x = rc_x_.process(x, dt, gain_, rc_ms_, tau_fast_);
            y = rc_y_.process(y, dt, gain_, rc_ms_, tau_fast_);
        }
        if (settle_en_)
        {
            auto s = settle_.process(x, y, dt);
            x = s.first; y = s.second;
        }

        return { StickPipelineDetail::to_int16(x), StickPipelineDetail::to_int16(y) };
    }

    inline void reset()
    {
        rc_x_.reset(); rc_y_.reset();
        settle_.reset();
        started_ = false;
    }

private:
    inline float measure_dt_ms()
    {
        const uint64_t now = time_us_64();
        if (!started_)
        {
            last_us_ = now;
            started_ = true;
            return StickPipelineCfg::DT_MIN_MS;
        }
        float dt = static_cast<float>(now - last_us_) / 1000.0f;
        last_us_ = now;
        if (dt < StickPipelineCfg::DT_MIN_MS) dt = StickPipelineCfg::DT_MIN_MS;
        if (dt > StickPipelineCfg::DT_MAX_MS) dt = StickPipelineCfg::DT_MAX_MS;
        return dt;
    }

    bool     rc_en_;
    bool     settle_en_;
    float    gain_     = 0.0f;
    float    rc_ms_    = 0.0f;
    float    tau_fast_ = 0.0f;
    uint64_t last_us_  = 0;
    bool     started_  = false;

    PipeRCAxis       rc_x_, rc_y_;
    PipeSettleVector settle_; 
};

#endif // _STICK_PIPELINE_H_