#pragma once
// Body shape in the running game (mm/BodyShape.hpp): the settings, one published state per frame and the guarded call on the pose thread.
//
// The game thread steps the shape together with the height factor (MotionHost.cpp BodyScalePublishLocked) and takes that factor's own weight:
// vehicles, mounting, a ragdoll, the get-up, first person, an unknown body and feeds that stop lead to the game's shape by the same rules
// and in the same frames. The body length is a part of the height factor (Applied() of mm/BodyScale.hpp), so the camera, the feet and every
// conversion between the world and the body follow it; the pose thread takes width, depth, waist and Root factor out of one published
// state, so length and width never belong to two different frames.
//
// Before the scripts have sent anything the figure is the game's body: the switch of the base figure (mm/BodyFigure.hpp g_own) starts off.
// Nobody sees that one change into the base figure. The stage needs a reported body, the scripts report it only after they have sent the
// settings of the session, and the first step with a known body, a usable rig or an open view takes the wanted figure at once. So the first
// frame with the third-person body has its final width, with the switch on and off.
//
// With a total of 0 (mm/BodyShape.hpp) the pose thread does one relaxed load. A rig that differs from the expected skeleton, or an exception
// in this stage, switches only this stage off (and the body length with it).

#include "mm/BodyFigure.hpp"
#include "mm/BodyScale.hpp"
#include "mm/BodyShape.hpp"
#include "mm/GameIntegration.hpp"

#include <atomic>
#include <cstdint>
#include <span>

namespace utpp::bodyshaperuntime
{
namespace bsh = mm::bodyshape;

// ---- settings (0 female / 1 male), per cent points against the base figure
inline std::atomic<float> g_sliders[2][4] = {};
// All eight or none: false = a value that is not a number, nothing changes.
inline bool SetSliders(const bsh::Sliders& aFemale, const bsh::Sliders& aMale)
{
    bsh::Sliders to[2];
    if (!bsh::Clamped(aFemale, to[0]) || !bsh::Clamped(aMale, to[1]))
        return false;
    for (int b = 0; b < 2; ++b)
    {
        g_sliders[b][0].store(to[b].width, std::memory_order_relaxed);
        g_sliders[b][1].store(to[b].depth, std::memory_order_relaxed);
        g_sliders[b][2].store(to[b].waist, std::memory_order_relaxed);
        g_sliders[b][3].store(to[b].length, std::memory_order_relaxed);
    }
    return true;
}
inline bsh::Sliders SlidersOf(int32_t aBody)
{
    if (aBody < 0 || aBody > 1)
        return {};
    const auto& s = g_sliders[aBody];
    return {s[0].load(std::memory_order_relaxed), s[1].load(std::memory_order_relaxed), s[2].load(std::memory_order_relaxed),
            s[3].load(std::memory_order_relaxed)};
}

// ---- the state of one frame (game thread -> pose thread)
struct State
{
    bsh::Factors factors;
    float root = 1.0f;  // Root factor of the same step: height x length
    int32_t body = -1;
};
inline mm::integ::SeqlockBuffer<State> g_state;
inline std::atomic<bool> g_active{false}; // the published state changes something
inline std::atomic<bool> g_usable{false}; // the armed rig fits and the stage never failed

inline std::atomic<uint64_t> g_written{0}, g_refused{0}; // poses since the last setting call

class Stepper
{
public:
    void Reset()
    {
        m_easing.Reset();
        m_factors = {};
        m_usable = false;
        m_body = -1;
        g_active.store(false, std::memory_order_release);
    }
    // After the height driver's step of the same frame. aAtOnce: its view just opened or is closed. Returns the length factor (1 = none).
    float Step(const mm::bodyscale::Driver& aHeight, bool aAtOnce, int32_t aBody, bool aEnabled, float aDt)
    {
        const bool usable = g_usable.load(std::memory_order_acquire), known = aBody == 0 || aBody == 1;
        // Another body and a rig that was not usable before start with the wanted figure: nothing of it was on screen to fade from.
        const bool atOnce = aAtOnce || !usable || !m_usable || aBody != m_body;
        m_usable = usable;
        m_body = aBody;
        const bsh::Sliders to = aEnabled && usable && known
                                    ? bsh::Total(SlidersOf(aBody), mm::bodyfigure::g_own.load(std::memory_order_relaxed))
                                    : bsh::Sliders{};
        const bsh::Sliders& now = m_easing.Step(to, aDt, atOnce);
        m_factors = bsh::FactorsOf(now, aHeight.Weight());
        const bool active = !m_factors.Neutral();
        if (active)
            g_state.Publish({m_factors, mm::bodyscale::WithLength(aHeight.Factor(), m_factors.length), aBody});
        g_active.store(active, std::memory_order_release);
        return m_factors.length;
    }
    bool Neutral() const { return m_factors.Neutral(); }

private:
    bsh::Easing m_easing;
    bsh::Factors m_factors;
    bool m_usable = false; // of the last step
    int32_t m_body = -1;
};

// ---- arm / disarm (game thread) and the pose thread
bsh::RigStatus OnArmed(uint64_t aRig, std::span<const uint64_t> aNames, std::span<const int16_t> aParents);
void OnDisarmed();
// Status, held bones and the segment / helper a refused rig failed on, for one log line.
int Describe(char* aOut, size_t aSize);
bool Failed(); // an exception switched the stage off for this session

inline bool Active() noexcept { return g_active.load(std::memory_order_relaxed); }
// Game thread, after the step of the frame: the factors its pose will be drawn with, all 1 while the stage sleeps.
inline bsh::Factors Drawn() noexcept
{
    State state;
    return Active() && g_state.Read(state) ? state.factors : bsh::Factors{};
}
// The player's pose right before the kinematics: writes the shape, sets the shadow skeleton again and notes the records for a running
// recording. True = written; aRoot is then the Root factor that belongs to it.
bool Draw(uint8_t* aDesc, void* aRig, int64_t aNow, float& aRoot);
} // namespace utpp::bodyshaperuntime
