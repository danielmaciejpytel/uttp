// Transactional same-feed native planar root kernel. No allocation or game
// state.
#pragma once
#include "MotionOffsetRoot.hpp"
#include "VisualRootFrame.hpp"
#include <cstdint>

#ifndef UTPP_ROOT_AHEAD_MUTATION
#define UTPP_ROOT_AHEAD_MUTATION 0 // 1 = Inputs::capsuleYawAhead is ignored (the frame follows the fed yaw): tests must FAIL
#endif

namespace utpp::mm::rootframe
{
// A capsule step (speed x time of one feed) that no movement covers is a teleport. The speed is above every recorded one on foot (the
// dash impulse peaks at 28 m/s) and the limit grows with the feed, so a dash at a low frame rate or a long frame in a sprint is movement.
inline constexpr float kMaxCapsuleSpeed = 35.f; // m/s
inline float TeleportStep(float dt)
{
    return std::fmax(.5f, std::isfinite(dt) ? kMaxCapsuleSpeed * dt : 0.f); // m
}
struct Inputs
{
    float dt = 0,
          actorYaw = 0; // ORIGINAL real seconds (before caller clamp), radians
    math::Vec3 capsuleDeltaCurrent{}, animationDeltaPreviousVisual{};
    float capsuleYawDelta = 0, animationYawDelta = 0;
    bool movingGround = false, montage = false, teleport = false, rootReliable = true;
    float staticTailWeight = 0;
    bool aimFacing = false;
    bool restRecenter = false; // UTPP rest recentering permission (MotionOffsetRoot.hpp): grounded, standing / crouching
    bool restTurnPlaying = false; // the matcher plays a turn-in-place clip: the fallback stays out of its way
    float lockMaxRate = 0;        // rad/s bound of the moving-aim lock (0 = 540 deg/s, MotionOffsetRoot.hpp Step::lockMaxRate)
    bool airFollow = false;       // Shooter mode in the air: bounded follow of the actor at lockMaxRate (MotionOffsetRoot.hpp Step::airFollow)
    bool holdOnGap = false;       // Shooter mode, standing: a frame gap (dt > 0.25 s) keeps the held visual heading instead of reseeding onto the actor
    float offsetAccel = 0;        // m/s^2 translation continuity bound (MotionOffsetRoot.hpp Step::offsetAccel), 0 = off
    float forwardLimit = -1;      // m forward limit along travel (MotionOffsetRoot.hpp Step::forwardLimit), < 0 = off
    // Turn of the capsule requested for the coming tick (rad). The pose of this feed is drawn with the capsule AFTER the tick's movement:
    // its translation is capsuleDeltaCurrent (velocity x dt) and its yaw actorYaw + capsuleYawAhead. The frame is kept relative to that
    // drawn capsule, so a turn that reaches the actor one feed after the clip turned (a long frame sizes both) adds no step to the
    // drawn heading. 0 = the drawn yaw is the fed yaw.
    float capsuleYawAhead = 0;
    // Yaw alignment (MotionOffsetRoot.hpp Step::yawAlign): the drawn heading turns toward the world yaw yawAlignWorld (rad) at half-life
    // yawAlignHalfLife (s), at most yawAlignMaxRate (rad/s).
    bool yawAlign = false;
    float yawAlignWorld = 0, yawAlignHalfLife = .05f, yawAlignMaxRate = 0;
    // Follow the capsule (MotionOffsetRoot.hpp Step::followCapsule): the yaw offset decays at followCapsuleHalfLife (s).
    bool followCapsule = false;
    float followCapsuleHalfLife = .06f;
    // Moving-aim accumulate (MotionOffsetRoot.hpp Step::aimAccumulate): the root heading lags the aimed world yaw aimLagWorld (rad, the
    // direction the aim offset turns to) by at most aimLagMax (rad) instead of being locked onto the capsule; past it the lag comes back at
    // the bounded follow rate, never beyond aimLagHard (rad).
    bool aimAccumulate = false, aimSquareUp = false;
    float aimLagWorld = 0, aimLagMax = 0, aimLagHard = motionRoot::kAimLagHardDefault;
    float teleportStep = .5f; // m, a longer capsule step in one feed reseeds the frame (the driver passes TeleportStep)
};
enum class Reseed
{
    None,
    First,
    Gap,
    Teleport
};
class Processor;
class Proposal
{
  public:
    const visualroot::Frame &Frame() const
    {
        return m_frame;
    }
    float VisualWorldYaw() const
    {
        return m_visual;
    }
    bool RootReliable() const
    {
        return m_reliable;
    }
    float StaticTailWeight() const
    {
        return m_tail;
    }
    uint64_t Epoch() const
    {
        return m_nextEpoch;
    }
    uint64_t Sequence() const
    {
        return m_baseSequence + 1;
    }
    Reseed Reseeded() const
    {
        return m_reseed;
    }
    // Inputs::capsuleYawAhead as used (0 under the mutation): the frame is relative to the fed actor turned by this angle.
    float Ahead() const
    {
        return m_ahead;
    }

  private:
    friend class Processor;
    const Processor *m_owner = nullptr;
    uint64_t m_baseEpoch = 0, m_baseSequence = 0, m_nextEpoch = 0;
    motionRoot::OffsetRoot m_native;
    visualroot::Frame m_frame{};
    float m_visual = 0, m_actor = 0, m_tail = 0, m_ahead = 0;
    bool m_reliable = false;
    Reseed m_reseed = Reseed::None;
};
class Processor
{
  public:
    bool Reset(float actorYaw)
    {
        if (!std::isfinite(actorYaw))
            return false;
        m_native.Reset();
        m_actor = Wrap(actorYaw);
        m_visual = m_actor;
        m_ahead = 0;
        m_initialized = true;
        m_first = true;
        ++m_epoch;
        m_sequence = 0;
        return true;
    }
    // Reset that keeps a held heading (Shooter mode: V stands, the camera has orbited her; a reseed must not turn her to face the camera).
    // The visual world yaw is aVisualYaw, the native offset is the difference to the actor.
    bool ResetHeld(float actorYaw, float aVisualYaw)
    {
        if (!std::isfinite(actorYaw) || !std::isfinite(aVisualYaw))
            return false;
        m_native.Reset();
        m_actor = Wrap(actorYaw);
        m_visual = Wrap(aVisualYaw);
        m_native.Seed(0, 0, Wrap(double(m_visual) - double(m_actor)));
        m_ahead = 0;
        m_initialized = true;
        m_first = false;
        ++m_epoch;
        m_sequence = 0;
        return true;
    }
    float PreviousVisualWorldYaw() const
    {
        return m_visual;
    }
    visualroot::Frame Frame() const
    {
        return {m_native.X(), m_native.Y(), m_native.Yaw()};
    }
    uint64_t Epoch() const
    {
        return m_epoch;
    }
    uint64_t Sequence() const
    {
        return m_sequence;
    }
    bool Prepare(const Inputs &in, Proposal &output) const
    {
        if (!std::isfinite(in.dt) || in.dt < 0 || !std::isfinite(in.actorYaw) ||
            !math::IsFinite(in.capsuleDeltaCurrent) || !math::IsFinite(in.animationDeltaPreviousVisual) ||
            !std::isfinite(in.capsuleYawDelta) || !std::isfinite(in.animationYawDelta) ||
            !std::isfinite(in.staticTailWeight) || in.staticTailWeight < 0 || in.staticTailWeight > 1 ||
            !(std::fabs(in.capsuleYawAhead) <= 3.14159265f))
            return false;
#if UTPP_ROOT_AHEAD_MUTATION == 1
        const float ahead = 0;
#else
        const float ahead = in.capsuleYawAhead;
#endif
        Proposal p;
        p.m_owner = this;
        p.m_baseEpoch = m_epoch;
        p.m_baseSequence = m_sequence;
        p.m_nextEpoch = m_epoch;
        p.m_native = m_native;
        // the drawn capsule: fed yaw + the coming tick's turn (Inputs::capsuleYawAhead)
        p.m_actor = Wrap(double(in.actorYaw) + ahead);
        p.m_ahead = ahead;
        p.m_tail = in.staticTailWeight;
        p.m_reliable = in.rootReliable && in.staticTailWeight == 0;
        const double displacement = std::hypot(double(in.capsuleDeltaCurrent.x), double(in.capsuleDeltaCurrent.y));
        if (!m_initialized || m_first)
            p.m_reseed = Reseed::First;
        else if (in.dt > .25f)
            p.m_reseed = Reseed::Gap;
        else if (in.teleport || displacement > in.teleportStep)
            p.m_reseed = Reseed::Teleport;
        if (p.m_reseed != Reseed::None)
        {
            p.m_native.Reset();
            p.m_visual = p.m_actor;
            if (in.holdOnGap && p.m_reseed == Reseed::Gap && m_initialized)
            {
                p.m_native.Seed(0, 0, Wrap(double(m_visual) - double(p.m_actor)));
                p.m_visual = m_visual;
            }
            if (p.m_reseed != Reseed::First)
                ++p.m_nextEpoch;
        }
        else if (in.dt == 0)
        {
            // No physical advancement: retain the last published frame and heading
            // even if an inconsistent zero-duration feed carries a different actor
            // transform.
            p.m_actor = m_actor;
            p.m_visual = m_visual;
            p.m_ahead = m_ahead;
        }
        else
        {
            motionRoot::Step step;
            step.dt = in.dt;
            // Both capsule motions as drawn: the translation in the axes of the drawn capsule, the yaw change of the drawn capsule (the
            // fed change plus the change of the coming turn; a requested turn that did not happen is taken back here on the next feed).
            float cx = 0, cy = 0;
            math::Rot2(-ahead, in.capsuleDeltaCurrent.x, in.capsuleDeltaCurrent.y, cx, cy);
            step.capsuleDeltaCurrent = {cx, cy, 0};
            step.capsuleYawDelta = Wrap(double(in.capsuleYawDelta) + ahead - m_ahead);
            step.animationDeltaVisual = {in.animationDeltaPreviousVisual.x, in.animationDeltaPreviousVisual.y, 0};
            step.animationYawDelta = in.animationYawDelta;
            step.movingGround = in.movingGround;
            step.montage = in.montage;
            step.aimFacing = in.aimFacing;
            step.restRecenter = in.restRecenter;
            step.turnPlaying = in.restTurnPlaying;
            step.lockMaxRate = in.lockMaxRate;
            step.airFollow = in.airFollow;
            step.offsetAccel = in.offsetAccel;
            if (in.yawAlign && std::isfinite(in.yawAlignWorld))
            {
                step.yawAlign = true;
                step.yawAlignTarget = Wrap(double(in.yawAlignWorld) - double(p.m_actor)); // relative to the drawn capsule
                step.yawAlignHalfLife = in.yawAlignHalfLife;
                step.yawAlignMaxRate = in.yawAlignMaxRate;
            }
            step.forwardLimit = in.forwardLimit;
            step.followCapsule = in.followCapsule;
            step.followCapsuleHalfLife = in.followCapsuleHalfLife;
            if (in.aimAccumulate && std::isfinite(in.aimLagWorld) && std::isfinite(in.aimLagMax) && in.aimLagMax > 0)
            {
                step.aimAccumulate = true;
                step.aimLagTarget = Wrap(double(in.aimLagWorld) - double(p.m_actor)); // relative to the drawn capsule
                step.aimLagMax = in.aimLagMax;
                step.aimLagHard = in.aimLagHard;
                step.aimSquareUp = in.aimSquareUp;
            }
            if (!p.m_native.Update(step))
                return false;
            p.m_visual = Wrap(double(p.m_actor) + p.m_native.Yaw());
        }
        p.m_frame = {p.m_native.X(), p.m_native.Y(), p.m_native.Yaw()};
        if (!visualroot::Valid(p.m_frame) || !std::isfinite(p.m_visual))
            return false;
        output = p;
        return true;
    }
    bool Commit(const Proposal &p)
    {
        if (p.m_owner != this || p.m_baseEpoch != m_epoch || p.m_baseSequence != m_sequence)
            return false;
        m_native = p.m_native;
        m_actor = p.m_actor;
        m_visual = p.m_visual;
        m_ahead = p.m_ahead;
        m_epoch = p.m_nextEpoch;
        ++m_sequence;
        m_initialized = true;
        m_first = false;
        return true;
    }

  private:
    static float Wrap(double yaw)
    {
        return float(std::remainder(yaw, 2 * 3.14159265358979323846));
    }
    motionRoot::OffsetRoot m_native;
    float m_actor = 0, m_visual = 0, m_ahead = 0;
    uint64_t m_epoch = 1, m_sequence = 0;
    bool m_initialized = false, m_first = true;
};
} // namespace utpp::mm::rootframe
