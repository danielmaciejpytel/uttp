#pragma once
// Idle breaks: deterministic, table-driven idle-break player for the motion driver (one owner: MotionDriver StepLocked).
//
// Rules (only the constants live here):
//  - State Controller: Idle Loop -> Idle Break when the Idle Loop state elapsed time > 3 s (strict). Idle Break -> Idle Loop by
//    "Animation Almost Complete" (!looping && time remaining <= 0.75 s && elapsed > 0) and "No Valid Anim". Idle Break leaves
//    through the aliases Idle -> Locomotion (IsMoving), -> In Air, -> Slide, and the re-entry rules (stance change, turn in place).
//    Every state resets on entry, so the 3 s timer restarts on each Idle Loop entry (after a break, after a transition).
//  - Entry functions: Idle Break = first chooser result (StartTime, BlendTime) with a forced blend; Idle Loop = the loop row of
//    the stance, BlendTime 0.75. The state machine blend stack blends with QuadraticInOut.
//  - Two chooser tables:
//    Neutral = the state machine table: Stand Neutral v06, v04 [-180, 10]
//      StartTime 0.6, v03 [-10, 180] StartTime 0.3, v02, v01; Crouch Neutral v01 [-10, 180], v02, v03, v04 [-180, 10],
//      v05 [-180, 10]; Get_AO_Yaw = select(RotationMode, OrientToMovement 0, Strafe AO lerped to 0 by Disable_AO, Aim 0);
//      idle loops M_Neutral_Stand_Idle_Loop / M_Neutral_Crouch_Idle_Loop. Stand v05 has no row.
//    Relaxed = stand breaks over the relaxed stand loop: Stand M_Relaxed_Stand_Idle_Break_v01 [-180, 10], v02..v07, v08 [-10, 180];
//      Crouch Neutral v01 [-10, 180], v02, v03, v04 [-180, 10], v05 [-180, 10]; StartTime 0, BlendTime 0.5; AO.X = the aim
//      yaw in every rotation mode, not reduced by Disable_AO; idle loops M_Relaxed_Stand_Idle_Loop / M_Neutral_Crouch_Idle_Loop.
//  - RandomizeColumn: all weights 1, RepeatProbabilityMultiplier 1 -> uniform pick among the rows that pass, repeats allowed.
//
// Kept differences (no equivalent state in the reference): `busy` (a weapon raised to aim, a reload, melee, traversal, a
// dodge, a vehicle / scene hand-over) blocks and interrupts like movement; the weapon mode can block breaks while a weapon or
// fists are drawn (Unarmed) or ask the host to holster first (Holster); the RNG is a seeded splitmix64 (the reference uses an
// unseeded global random stream, so only the distribution, not the sequence, can match); with the Neutral table the loop after
// a break resumes at the motion matcher's phase (the reference restarts the loop row at StartTime 0). Transition order per
// update follows the state machine: rules are evaluated on the values of the previous update, then the active state's elapsed
// time and the clip time advance by dt.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace utpp::mm::idlebreak
{
enum class Stance : uint8_t
{
    Stand = 0,
    Crouch = 1
};

enum class Table : uint8_t
{
    Neutral = 0,
    Relaxed = 1
};

enum class WeaponMode : uint8_t
{
    Always = 0,  // breaks play with a weapon / fists drawn too (as the reference)
    Unarmed = 1, // a drawn weapon / fists blocks breaks (and the Relaxed loop override)
    Holster = 2  // after the idle timer with a weapon drawn, ask the host to holster it, then breaks play as unarmed
};

enum class AoRule : uint8_t
{
    StrafeLerped, // Get_AO_Yaw: 0 outside Strafe, in Strafe the AO yaw lerped to 0 by Disable_AO
    Always        // AO.X: the aim yaw in every rotation mode, no Disable_AO
};

struct Row
{
    std::string_view clip;
    Stance stance;
    bool hasAoRange; // FloatRange bound on this row; otherwise the row passes for any yaw
    float aoYawMin;
    float aoYawMax;
    float startTime;
    float blendTime;
    float weight;
};

// Neutral table, chooser order (Stand Idle Loops rows 1-5, Crouch Idle Loops rows 1-5; row 0 of each is the Idle Loop).
inline constexpr Row kRows[] = {
    {"M_Neutral_Stand_Idle_Break_v06", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Stand_Idle_Break_v04", Stance::Stand, true, -180.0f, 10.0f, 0.6f, 0.5f, 1.0f},
    {"M_Neutral_Stand_Idle_Break_v03", Stance::Stand, true, -10.0f, 180.0f, 0.3f, 0.5f, 1.0f},
    {"M_Neutral_Stand_Idle_Break_v02", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Stand_Idle_Break_v01", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v01", Stance::Crouch, true, -10.0f, 180.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v02", Stance::Crouch, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v03", Stance::Crouch, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v04", Stance::Crouch, true, -180.0f, 10.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v05", Stance::Crouch, true, -180.0f, 10.0f, 0.0f, 0.5f, 1.0f},
};
inline constexpr int kRowCount = static_cast<int>(sizeof(kRows) / sizeof(kRows[0]));
inline constexpr std::string_view kUnlistedClip = "M_Neutral_Stand_Idle_Break_v05"; // exported, no chooser row
inline constexpr std::string_view kIdleLoopClip[2] = {"M_Neutral_Stand_Idle_Loop", "M_Neutral_Crouch_Idle_Loop"};

// Relaxed table, chooser order (Idle Breaks rows 0-12).
inline constexpr Row kRelaxedRows[] = {
    {"M_Relaxed_Stand_Idle_Break_v01", Stance::Stand, true, -180.0f, 10.0f, 0.0f, 0.5f, 1.0f},
    {"M_Relaxed_Stand_Idle_Break_v02", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Relaxed_Stand_Idle_Break_v03", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Relaxed_Stand_Idle_Break_v04", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Relaxed_Stand_Idle_Break_v05", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Relaxed_Stand_Idle_Break_v06", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Relaxed_Stand_Idle_Break_v07", Stance::Stand, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Relaxed_Stand_Idle_Break_v08", Stance::Stand, true, -10.0f, 180.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v01", Stance::Crouch, true, -10.0f, 180.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v02", Stance::Crouch, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v03", Stance::Crouch, false, 0.0f, 0.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v04", Stance::Crouch, true, -180.0f, 10.0f, 0.0f, 0.5f, 1.0f},
    {"M_Neutral_Crouch_Idle_Break_v05", Stance::Crouch, true, -180.0f, 10.0f, 0.0f, 0.5f, 1.0f},
};
inline constexpr int kRelaxedRowCount = static_cast<int>(sizeof(kRelaxedRows) / sizeof(kRelaxedRows[0]));
inline constexpr int kMaxRows = 13;
static_assert(kRowCount <= kMaxRows && kRelaxedRowCount <= kMaxRows);

struct TableDef
{
    const Row* rows;
    int count;
    std::string_view idleLoop[2]; // the Idle Loop row of each stance
    bool forcedLoop[2];           // the loop differs from the motion database's idle loop: the driver shows it itself
    AoRule ao;
};

inline constexpr TableDef kTables[2] = {
    {kRows, kRowCount, {"M_Neutral_Stand_Idle_Loop", "M_Neutral_Crouch_Idle_Loop"}, {false, false}, AoRule::StrafeLerped},
    {kRelaxedRows, kRelaxedRowCount, {"M_Relaxed_Stand_Idle_Loop", "M_Neutral_Crouch_Idle_Loop"}, {true, false}, AoRule::Always},
};

inline const TableDef& Def(Table aTable)
{
    return kTables[aTable == Table::Relaxed ? 1 : 0];
}

inline constexpr float kBreakAfterIdleSeconds = 3.0f;     // Idle Loop elapsed > 3 (strict)
inline constexpr float kAlmostCompleteSeconds = 0.75f;    // time remaining <= 0.75
inline constexpr float kIdleLoopBlendTime = 0.75f;        // Idle Loop row BlendTime
inline constexpr float kDefaultInterruptBlendTime = 0.5f; // ground -> ground motion blend

// QuadraticInOut (the state machine blend stack's blend option): ease in / out of degree 2 on [0, 1].
inline float QuadraticInOut(float aT)
{
    const float t = std::clamp(aT, 0.0f, 1.0f);
    return t < 0.5f ? 2.0f * t * t : 1.0f - 2.0f * (1.0f - t) * (1.0f - t);
}

// Deterministic RNG (splitmix64). NextFloat01 in [0, 1) with 24-bit resolution.
struct Rng
{
    uint64_t state = 0;
    explicit Rng(uint64_t aSeed = 1) : state(aSeed) {}
    uint64_t Next()
    {
        uint64_t z = (state += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    float NextFloat01() { return static_cast<float>(Next() >> 40) * (1.0f / 16777216.0f); }
};

// Neutral table Get_AO_Yaw: 0 in OrientToMovement / Aim; in Strafe the AO yaw lerped to 0 by the current Disable_AO value.
inline float ChooserAoYaw(bool aStrafe, float aAoYawDeg, float aDisableAO)
{
    return aStrafe ? aAoYawDeg * (1.0f - std::clamp(aDisableAO, 0.0f, 1.0f)) : 0.0f;
}

// Chooser yaw of a table (aAoYawDeg in the reference convention: + = right of the character).
inline float TableAoYaw(const TableDef& aDef, bool aStrafe, float aAoYawDeg, float aDisableAO)
{
    if (!std::isfinite(aAoYawDeg))
        return 0.0f;
    return aDef.ao == AoRule::Always ? aAoYawDeg : ChooserAoYaw(aStrafe, aAoYawDeg, aDisableAO);
}

inline bool RowPasses(const Row& aRow, Stance aStance, float aChooserAoYaw)
{
    if (aRow.stance != aStance)
        return false;
    return !aRow.hasAoRange || (aChooserAoYaw >= aRow.aoYawMin && aChooserAoYaw <= aRow.aoYawMax);
}

// RandomizeColumn over the rows that pass the stance / FloatRange columns: weighted pick, one draw per call when at least one
// row passes. aAvailable (optional, aDef.count entries) removes rows whose clip is not loaded. Returns the row index or -1.
inline int SelectRow(const TableDef& aDef, Stance aStance, float aChooserAoYaw, Rng& aRng, const bool* aAvailable = nullptr)
{
    float total = 0.0f;
    int last = -1;
    for (int i = 0; i < aDef.count; ++i)
        if ((!aAvailable || aAvailable[i]) && RowPasses(aDef.rows[i], aStance, aChooserAoYaw) && aDef.rows[i].weight > 0.0f)
        {
            total += aDef.rows[i].weight;
            last = i;
        }
    if (last < 0)
        return -1;
    float r = aRng.NextFloat01() * total;
    for (int i = 0; i < aDef.count; ++i)
    {
        if ((aAvailable && !aAvailable[i]) || !RowPasses(aDef.rows[i], aStance, aChooserAoYaw) || aDef.rows[i].weight <= 0.0f)
            continue;
        if (r < aDef.rows[i].weight)
            return i;
        r -= aDef.rows[i].weight;
    }
    return last; // rounding
}

// Neutral table (kRows indices).
inline int SelectRow(Stance aStance, float aChooserAoYaw, Rng& aRng, const bool* aAvailable = nullptr)
{
    return SelectRow(kTables[0], aStance, aChooserAoYaw, aRng, aAvailable);
}

// Runtime data of one clip (duration = (num_frames - 1) / fps).
struct ClipData
{
    float duration = 0.0f;
    float fps = 30.0f;
    bool looping = false;
    std::vector<float> disableAO; // per-frame Disable_AO samples; empty = no curve (0)

    float DisableAOAt(float aTime) const
    {
        if (disableAO.empty() || fps <= 0.0f)
            return 0.0f;
        const float f = std::clamp(aTime * fps, 0.0f, static_cast<float>(disableAO.size() - 1));
        const size_t i0 = static_cast<size_t>(f);
        const size_t i1 = std::min(i0 + 1, disableAO.size() - 1);
        const float a = f - static_cast<float>(i0);
        return std::clamp(disableAO[i0] + (disableAO[i1] - disableAO[i0]) * a, 0.0f, 1.0f);
    }
};

enum class Event : uint8_t
{
    None,
    StartBreak,     // play `clip` from `startTime`, blend `blendTime` (0.5)
    EndBreak,       // back to the idle loop `clip`, blend 0.75 (the break clip has <= 0.75 s left and blends out)
    Interrupt,      // break cut by movement / air / stance / turn / busy / weapon; the driver hands back to the matcher
    NoValidAnim,    // no row passed: Idle Break -> Idle Loop at once, timer restarts
    LoopStart,      // the table's own idle loop (forced loop) starts at 0 over 0.75 s
    LoopEnd,        // the forced loop hands back to the matcher (blocked)
    HolsterRequest  // WeaponMode::Holster: the idle timer ran out with a weapon drawn; the host should holster it
};

enum class Phase : uint8_t
{
    IdleLoop,
    Break
};

struct Inputs
{
    float dt = 0.0f;
    Stance stance = Stance::Stand;
    bool moving = false;        // IsMoving(): the movement state is Moving
    bool inAir = false;         // not on the ground (air, slide)
    bool turnInPlace = false;   // ShouldTurnInPlace() (or another turn on the spot)
    bool idleLoopActive = true; // the motion matcher plays the database idle loop of the stance (false: transition / landing / turn)
    bool busy = false;          // kept difference: a state with no reference equivalent (aim raise, reload, melee, traversal, ...)
    bool weaponDrawn = false;   // a weapon or fists drawn (WeaponMode)
    bool strafe = false;        // RotationMode == Strafe (Neutral table only)
    float aoYawDeg = 0.0f;      // aim yaw relative to the character, + = right (reference convention), before Disable_AO
    float interruptBlendTime = kDefaultInterruptBlendTime; // blend-out of the break after Interrupt
};

struct Output
{
    Event event = Event::None;
    int row = -1;               // table row of the break for StartBreak / EndBreak / Interrupt / while playing
    std::string_view clip;      // StartBreak: break clip, EndBreak / LoopStart: idle loop of the stance, else empty
    float startTime = 0.0f;     // StartBreak
    float blendTime = 0.0f;     // StartBreak 0.5, EndBreak / LoopStart 0.75, Interrupt: interruptBlendTime
    Phase phase = Phase::IdleLoop;
    float idleTime = 0.0f;      // Idle Loop state elapsed time
    float breakClipTime = 0.0f; // time in the playing (or blending-out) break clip
    float breakWeight = 0.0f;   // QuadraticInOut weight of the break clip (blend in / blend out)
    float disableAO = 0.0f;     // breakWeight * Disable_AO(breakClipTime)
    // what the driver shows this update: a break row (showRow >= 0), the forced idle loop (showLoop), else the matcher's pick
    int showRow = -1;
    bool showLoop = false;
    float loopTime = 0.0f;      // time in the forced idle loop
    bool restart = false;       // the shown clip starts a new timeline this update (blend blendTime, QuadraticInOut)
    bool holsterPending = false; // WeaponMode::Holster: a holster was asked for in this idle stretch
};

class Controller
{
public:
    explicit Controller(uint64_t aSeed = 1, Table aTable = Table::Neutral, WeaponMode aWeapon = WeaponMode::Always)
        : m_rng(aSeed), m_def(&Def(aTable)), m_weapon(aWeapon)
    {
    }

    const TableDef& Definition() const { return *m_def; }
    WeaponMode Weapon() const { return m_weapon; }

    // Registers a loaded clip: a break row (non-looping, longer than its StartTime) or the forced idle loop of a stance (looping).
    void SetClip(std::string_view aName, const ClipData& aData)
    {
        for (int i = 0; i < m_def->count; ++i)
            if (m_def->rows[i].clip == aName)
            {
                m_clips[i] = aData;
                m_available[i] = !aData.looping && aData.duration > m_def->rows[i].startTime;
            }
        for (int s = 0; s < 2; ++s)
            if (m_def->forcedLoop[s] && m_def->idleLoop[s] == aName)
            {
                m_loop[s] = aData;
                m_loopAvailable[s] = aData.looping && aData.duration > 0.0f;
            }
    }

    void Reset()
    {
        m_phase = Phase::IdleLoop;
        m_idle = 0.0f;
        m_row = -1;
        m_tailRow = -1;
        m_hasLastStance = false;
        m_loopOn = false;
        m_loopTime = 0.0f;
        m_holsterPending = false;
        m_lastDisableAO = 0.0f;
    }

    // RNG state: a rebuilt controller (new clips, table or weapon mode) continues the sequence of the one it replaces
    uint64_t RngState() const { return m_rng.state; }
    void SetRngState(uint64_t aState) { m_rng.state = aState; }

    Phase GetPhase() const { return m_phase; }
    bool LoopShown() const { return m_loopOn; }
    bool Available(int aRow) const { return aRow >= 0 && aRow < m_def->count && m_available[aRow]; }

    Output Update(const Inputs& aIn)
    {
        const float dt = std::isfinite(aIn.dt) ? std::max(0.0f, aIn.dt) : 0.0f;
        const bool stanceChanged = m_hasLastStance && aIn.stance != m_lastStance;
        m_lastStance = aIn.stance;
        m_hasLastStance = true;
        const bool motionBlocked = aIn.moving || aIn.inAir || aIn.turnInPlace || stanceChanged || !aIn.idleLoopActive || aIn.busy;
        if (motionBlocked || !aIn.weaponDrawn)
            m_holsterPending = false; // the requests belong to one idle stretch with the weapon out
        const bool weaponBlocks = aIn.weaponDrawn && m_weapon != WeaponMode::Always;
        const bool blocked = motionBlocked || weaponBlocks;
        const int si = static_cast<int>(aIn.stance) & 1;
        const bool loopWanted = !blocked && m_def->forcedLoop[si] && m_loopAvailable[si];
        Output out;

        // blend-out tail of a finished / interrupted break
        if (m_tailRow >= 0)
        {
            m_tailTime += dt;
            m_tailElapsed += dt;
            if (m_tailElapsed >= m_tailBlend)
                m_tailRow = -1;
        }

        // transition rules on the previous update's values
        if (m_phase == Phase::Break)
        {
            if (blocked)
            {
                out.event = Event::Interrupt;
                out.row = m_row;
                out.blendTime = std::max(0.0f, aIn.interruptBlendTime);
                StartTail(out.blendTime);
                m_idle = 0.0f;
                m_loopOn = false;
            }
            else if (m_breakElapsed > 0.0f && m_clips[m_row].duration - m_clipTime <= kAlmostCompleteSeconds)
            {
                out.event = Event::EndBreak;
                out.row = m_row;
                out.clip = m_def->idleLoop[si];
                out.blendTime = kIdleLoopBlendTime;
                StartTail(kIdleLoopBlendTime);
                m_idle = 0.0f;
                m_loopOn = loopWanted;
                m_loopTime = 0.0f;
                out.restart = loopWanted;
            }
        }
        else if (blocked)
        {
            m_idle = 0.0f;
            if (m_loopOn)
            {
                out.event = Event::LoopEnd;
                out.blendTime = std::max(0.0f, aIn.interruptBlendTime);
                m_loopOn = false;
            }
            // WeaponMode::Holster: the timer runs with the weapon out (nothing else blocks); each time it runs out, ask (a request
            // the script refused, in combat for example, comes again while V keeps standing)
            if (!motionBlocked && aIn.weaponDrawn && m_weapon == WeaponMode::Holster)
            {
                m_holsterIdle += dt;
                if (m_holsterIdle > kBreakAfterIdleSeconds)
                {
                    out.event = Event::HolsterRequest;
                    m_holsterPending = true;
                    m_holsterIdle = 0.0f;
                }
            }
            else
                m_holsterIdle = 0.0f;
        }
        else if (!m_loopOn && loopWanted)
        {
            // Idle Loop entry of a table whose loop is not the database's: the loop row at StartTime 0, blend 0.75
            out.event = Event::LoopStart;
            out.clip = m_def->idleLoop[si];
            out.blendTime = kIdleLoopBlendTime;
            out.restart = true;
            m_loopOn = true;
            m_loopTime = 0.0f;
            m_idle = 0.0f;
        }
        else if (m_idle > kBreakAfterIdleSeconds)
        {
            const float yaw = TableAoYaw(*m_def, aIn.strafe, aIn.aoYawDeg, m_lastDisableAO);
            const int row = SelectRow(*m_def, aIn.stance, yaw, m_rng, m_available);
            m_idle = 0.0f;
            if (row < 0)
            {
                out.event = Event::NoValidAnim;
            }
            else
            {
                const Row& r = m_def->rows[row];
                out.event = Event::StartBreak;
                out.row = row;
                out.clip = r.clip;
                out.startTime = r.startTime;
                out.blendTime = r.blendTime;
                out.restart = true;
                m_phase = Phase::Break;
                m_row = row;
                m_clipTime = r.startTime;
                m_breakElapsed = 0.0f;
                m_tailRow = -1;
            }
        }
        if (!(blocked && !motionBlocked && aIn.weaponDrawn && m_weapon == WeaponMode::Holster))
            m_holsterIdle = 0.0f;

        // advance the active state
        if (m_phase == Phase::Break)
        {
            m_clipTime += dt;
            m_breakElapsed += dt;
        }
        else if (!blocked && out.event != Event::NoValidAnim)
        {
            m_idle += dt;
        }
        if (m_loopOn && m_phase == Phase::IdleLoop && !out.restart)
        {
            m_loopTime += dt;
            if (m_loop[si].duration > 0.0f)
                m_loopTime = std::fmod(m_loopTime, m_loop[si].duration);
        }

        out.phase = m_phase;
        out.idleTime = m_idle;
        out.holsterPending = m_holsterPending;
        if (m_phase == Phase::Break)
        {
            if (out.row < 0)
                out.row = m_row;
            const float blend = m_def->rows[m_row].blendTime;
            out.breakClipTime = m_clipTime;
            out.breakWeight = blend > 0.0f ? QuadraticInOut(m_breakElapsed / blend) : 1.0f;
            out.disableAO = out.breakWeight * m_clips[m_row].DisableAOAt(m_clipTime);
            out.showRow = m_row;
        }
        else
        {
            if (m_tailRow >= 0)
            {
                out.breakClipTime = m_tailTime;
                out.breakWeight = m_tailBlend > 0.0f ? m_tailWeight0 * (1.0f - QuadraticInOut(m_tailElapsed / m_tailBlend)) : 0.0f;
                out.disableAO = out.breakWeight * m_clips[m_tailRow].DisableAOAt(m_tailTime);
            }
            out.showLoop = m_loopOn;
            out.loopTime = m_loopTime;
        }
        m_lastDisableAO = out.disableAO;
        return out;
    }

private:
    void StartTail(float aBlend)
    {
        const float blendIn = m_def->rows[m_row].blendTime;
        m_tailWeight0 = blendIn > 0.0f ? QuadraticInOut(m_breakElapsed / blendIn) : 1.0f;
        m_tailRow = aBlend > 0.0f ? m_row : -1;
        m_tailTime = m_clipTime;
        m_tailElapsed = 0.0f;
        m_tailBlend = aBlend;
        m_phase = Phase::IdleLoop;
        m_row = -1;
    }

    Rng m_rng;
    const TableDef* m_def;
    WeaponMode m_weapon;
    ClipData m_clips[kMaxRows];
    bool m_available[kMaxRows] = {};
    ClipData m_loop[2];
    bool m_loopAvailable[2] = {};
    Phase m_phase = Phase::IdleLoop;
    float m_idle = 0.0f;
    int m_row = -1;
    float m_clipTime = 0.0f;
    float m_breakElapsed = 0.0f;
    int m_tailRow = -1;
    float m_tailTime = 0.0f;
    float m_tailElapsed = 0.0f;
    float m_tailBlend = 0.0f;
    float m_tailWeight0 = 0.0f;
    float m_lastDisableAO = 0.0f;
    bool m_loopOn = false;
    float m_loopTime = 0.0f;
    bool m_holsterPending = false;
    float m_holsterIdle = 0.0f;
    Stance m_lastStance = Stance::Stand;
    bool m_hasLastStance = false;
};
} // namespace utpp::mm::idlebreak
