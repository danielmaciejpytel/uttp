#pragma once
// Running pace after a climb or vault (setting traversal.exitKeepPace, default on). Header-only, allocation-free, deterministic
// (feed dt only).
//
// The game ends its own climb or mantle (PSM LocomotionDetailed Climb 8 / Vault 9) with an almost still capsule even while the
// stick is held. Back on the ground, the capsule acceleration of the motion set's start profile (~3.75 m/s^2 at a run) then needs
// 0.6 - 1.0 s to reach the run speed again, and the animations follow that slow capsule: a start from standing right after the
// climb. The hand-back from the traversal detail opens a short window; while it is open, the stick is held and the capsule is
// below the locomotion speed, the host leaves the game's own acceleration in place (target 0). The window ends after windowS,
// when the capsule reaches speedFraction of the locomotion speed, or when the stick is released.
// The locomotion speed is the larger of the current state's and the one before the traversal (EntryLoco): the game reports Stand
// on the feeds after a sprint climb (the capsule settles onto the top for ~0.2 s) and restores Sprint only on the landing, so a
// run-speed bound alone closed the window before the sprint came back.
#include <cstdint>

namespace utpp::mm::travexit
{
struct Params
{
    float windowS = 0.4f;       // s after the hand-back
    float minInput = 0.5f;      // |move input| above this counts as held
    float speedFraction = 0.9f; // the window ends at this fraction of the locomotion speed
    float maxDtS = 0.1f;        // a longer feed gap counts as this long (the window is not stretched by a hitch)
};

class Window
{
public:
    explicit Window(const Params& aParams = {}) : m_p(aParams) {}

    void Reset()
    {
        m_inTrav = false;
        m_open = false;
        m_age = 0.0f;
        m_groundLoco = 0;
        m_entryLoco = 0;
    }

    // Every real locomotion feed: aTraversal = the PSM traversal detail (Climb 8 / Vault 9) in this feed, aDt = feed dt (s),
    // aLoco = the fed locomotion state (1 stand, 2 crouch, 3 sprint; 0 = other).
    void Feed(bool aTraversal, float aDt, int aLoco = 0)
    {
        if (aTraversal)
        {
            if (!m_inTrav)
                m_entryLoco = m_groundLoco; // the gait V had running into the obstacle
            m_inTrav = true;
            m_open = false; // a new traversal (a climb right after a mantle) waits for its own hand-back
            return;
        }
        if (m_inTrav)
        {
            m_inTrav = false;
            m_open = true;
            m_age = 0.0f;
            ++m_opens;
            return;
        }
        if (!m_open && aLoco > 0 && aLoco < 4)
            m_groundLoco = aLoco;
        if (m_open)
        {
            const float dt = (aDt > 0.0f && aDt == aDt) ? (aDt < m_p.maxDtS ? aDt : m_p.maxDtS) : 0.0f;
            m_age += dt;
            if (m_age > m_p.windowS)
                m_open = false;
        }
    }

    // Acceleration query: does the window keep the game's own acceleration? aInput = |move input|, aSpeed = horizontal capsule
    // speed, aTargetSpeed = the locomotion speed of the state (m/s). A released stick or a capsule at speed ends the window.
    bool Want(float aInput, float aSpeed, float aTargetSpeed)
    {
        if (!m_open)
            return false;
        if (!(aInput > m_p.minInput) || !(aTargetSpeed > 0.0f) || !(aSpeed < m_p.speedFraction * aTargetSpeed))
        {
            m_open = false;
            return false;
        }
        return true;
    }

    bool Open() const { return m_open; }
    int EntryLoco() const { return m_open ? m_entryLoco : 0; } // locomotion state before the traversal while the window is open
    float Age() const { return m_age; }
    uint64_t Opens() const { return m_opens; }

private:
    Params m_p;
    bool m_inTrav = false;
    bool m_open = false;
    float m_age = 0.0f;
    uint64_t m_opens = 0;
    int m_groundLoco = 0; // last fed locomotion state 1..3 outside a traversal and an open window
    int m_entryLoco = 0;  // m_groundLoco when the traversal began
};
} // namespace utpp::mm::travexit
