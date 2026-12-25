#pragma once
// Local bundle loader and guarded TPP runtime bridge for the skin helper recompute.
#include "mm/MappingCycleReceipt.hpp"
#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace utpp::mm::integ { struct PoseSnapshot; }

namespace utpp::bodyhelperruntime
{
struct Counters
{
    uint64_t evaluated=0,rejected=0,buildFailed=0,proposed=0,proposedRecords=0;
    // commitRejected = every Commit refusal; jumpRejected = the subset refused because a helper's local translation would move by more
    // than the sanity bound (mm/BodyHelperCommit.hpp kMaxTranslationDelta).
    uint64_t applied=0,appliedRecords=0,commitRejected=0,jumpRejected=0;
    // Hot-gate rejections by reason (mm/BodyHelperAdmission.hpp Reject, index 0 unused):
    // 1 ragdoll, 2 gate (disabled/fault/owner/armed/MM off), 3 identity, 4 perspective, 5 mapping-cycle receipt, 6 body.
    std::array<uint64_t,7> rejectReason{};
};

// Coverage of the recompute by core writer (mm/CoreWriteRecord.hpp): every player FK call is counted once under its outcome, for each
// writer that wrote core bones in it, and under the row kNoWriter when no layer wrote. Outcome 0 = committed; 1..6 = the hot-gate
// rejection reasons (same numbering as Counters::rejectReason); then build failure, commit refusal, not evaluated (the call never
// reached Evaluate: no mapping-cycle policy for the rig, ragdoll, helpers disabled) and proposed only (PROBE). Weight-0 writer recompute
// (SetZeroWriterRecompute): ref = a call no layer wrote inside the window, the engine's deviation from the graph was measured and nothing
// written; fade = such a call written while the deviation fades back after a written run; noref = a weight-0 writer's call refused for
// lack of a recent measured deviation (nothing written). A call with the mark of the body's own lengths (mm/BodyHelperAdmission.hpp
// OwnLengths) is counted as commit when its receipt serves the body, as fade while it does not and the helpers are still written (kept for
// 0.1 s, then led to the engine's values), and as receipt after that.
enum class Outcome : uint32_t { Committed, Ragdoll, Gate, Identity, Perspective, Receipt, Body, Build, Commit, NotEvaluated, ProposedOnly,
                                Reference, Fade, NoReference, Count };
inline constexpr const char* kOutcomeNames[size_t(Outcome::Count)] = {
    "commit", "ragdoll", "gate", "identity", "perspective", "receipt", "body", "build", "commitrej", "noeval", "probe",
    "ref", "fade", "noref"};
inline constexpr size_t kWriterRows = 9; // mm::corewrite::kWriterCount writers + kNoWriter
inline constexpr size_t kNoWriter = 8;
struct Coverage
{
    uint64_t calls = 0; // player FK calls counted (evaluated or not)
    std::array<std::array<uint64_t,size_t(Outcome::Count)>,kWriterRows> byWriter{};
};

// Load reads the private <directoryDll>/skin_helpers folder: mode.txt plus one bundle per body in man/ and woman/
// (program.ir + binding.dat each). The bundles are admitted independently; a missing, broken or unapproved bundle of one body
// never disables the other (Load returns false only when no bundle is usable). PROBE only computes. APPLY is admitted only for
// a bundle whose exact file hashes are compiled into the DLL (mm/BodyHelperAdmission.hpp); mode.txt never authorises a bundle
// and structural validation alone never promotes an offline-only one.
// woman_mesh/ holds the woman's bundle for the bone lengths of her mesh. It belongs to the bundle in woman/ and never runs alone: when
// it is missing or refused, or when it does not fit the bundle in woman/, everything works as if the folder were not there.
bool Enabled() noexcept;
bool ApplyEnabled() noexcept;
bool Load(const std::wstring& directoryDll);

// Cold arm-time preparation, called while disarmed. Parent indices and names
// must describe the merged player rig in bone-buffer order. A plan is prepared for every loaded bundle the rig fits (at least the
// approved base bones, the bones the bundle reads and writes in the approved layout); Evaluate picks the one of the live body.
bool PrepareArm(uint64_t rig,std::span<const int16_t> parents,
                std::span<const uint64_t> names,
                std::span<const uint64_t> requiredHelpers);

// Builds a bounded proposal; APPLY performs guarded commit. Caller must pass the receipt
// consumed for this exact FK invocation after validating its descriptor/bones
// identity; Receipt itself does not carry those pointers. The core write record of the calling thread (mm/CoreWriteRecord.hpp) says
// which layers wrote core bones in this call; the outcome is counted for each of them (Coverage).
bool Evaluate(uint8_t* desc,uint8_t* bones,uint32_t count,uint64_t rig,
              const mm::mappingcycle::Receipt& receipt,int64_t now) noexcept;
// One more row of a running recording of the recomputed pose (BodyDeformerTrace.hpp PostHelperCapture): the records after the body shape stage
// wrote them, which is what the kinematics receive. Same thread and call as the Evaluate that recomputed the helpers; the row carries the
// receipt of that recompute and a later time, so a reader that takes the row nearest to the frame still finds the first one. Nothing
// without a recording.
void NoteAfterShape(const uint8_t* desc,const uint8_t* bones,uint32_t count,uint64_t rig,int64_t now) noexcept;
// A player FK call that did not reach Evaluate (aRecord = its core write record). No-op while the helpers are disabled.
void NoteNotEvaluated(uint32_t aRecord) noexcept;
// Bone lengths of the drawn female body. In a call with the mark mm::corewrite::kBodyLengths, Evaluate reads the share of her mesh lengths
// from the records themselves (forearms and hands, mm/BodyHelperBlend.hpp) and uses the helper constants of exactly that share: 0 = the
// lengths of the player rig. Without the mark the constants are the rig's, whatever the records hold.
// The layer that writes the lengths asks QueryDrawnLengths first, on the pose thread, before it writes. On any answer other than Ready it
// must leave (or lead) the lengths at the rig's: the engine then places the helpers itself, always for the rig's lengths, and other
// lengths would move the skin by up to 2.5 cm. On a pose the mod does not own HelpersNotWritten ends only after a call with the mark, so the
// layer marks such a call without writing a length.
enum class MeshLengths : uint32_t
{
    Ready,             // may be drawn in this frame
    Off,               // helpers disabled, not in APPLY mode, or a fault was latched
    NotArmed,          // no plan for the rig of the pose
    NoBundle,          // the mesh-length bundle is missing, was refused, or does not fit
    Ragdoll,           // the engine owns the pose
    Body,              // the live body has no mesh-length bundle (Male V, or not reported yet)
    Motion,            // QueryMeshLengths only: motion inactive, or the pose has weight 0 or is stale: the frame shows the game's own pose
    Perspective,       // no permission to write the third-person pose
    HelpersNotWritten, // the previous player FK call did not commit the helpers for a published pose or with the mark
    Count
};
inline constexpr const char* kMeshLengthsNames[size_t(MeshLengths::Count)] = {
    "ready", "off", "not armed", "no bundle", "ragdoll", "body", "motion", "perspective", "helpers not written"};
MeshLengths QueryMeshLengths(const mm::integ::PoseSnapshot& pose,int64_t now) noexcept; // no lock, no allocation; now = QPC ticks
// The same for every drawn pose, also the game's own and one the mod holds at weight 0 (never answers Motion).
//   aBody       the reported body (mm::integ::KnownBody)
//   aShownTpp   the vehicle camera shows the third-person body; false = the camera's permission to write the pose decides
//   aNeedMesh   the woman's lengths need her second bundle (NoBundle without it); false for a body that keeps the lengths of the rig
MeshLengths QueryDrawnLengths(uint64_t aRig,int32_t aBody,bool aShownTpp,bool aNeedMesh,int64_t aNow) noexcept;
// The armed plan can draw her own lengths: the second bundle is attached and the rig leaves no helper to the engine. The same value is
// stored in mm::bodyfigure::g_meshReady at every arm and Disable; OnDisarmed clears it (call it when the player rig is given up).
bool MeshLengthsArmed() noexcept;
void OnDisarmed() noexcept;

// Recompute on the frames of the weight-0 core writers (mm/BodyHelperAdmission.hpp Route, mm/BodyHelperCarry.hpp). On by default; off =
// the FK detour opens no window and Evaluate takes the published-pose path only (the behaviour without this feature).
void SetZeroWriterRecompute(bool aOn) noexcept;
bool ZeroWriterRecompute() noexcept;
Coverage ReadCoverage() noexcept;
// Atomic fail-closed switch for callback fault handlers. Active storage remains
// retained until DLL shutdown, so a concurrent animation callback cannot UAF.
void Disable() noexcept;
Counters ReadCounters() noexcept;
// Cold path: owned + compensated-child hashes of the loaded approved bundle (empty otherwise). The mapping-cycle
// receipt uses it as the required-helper catalog when the early stage is off (FK stage, UTPP_EARLY_POSE_OFF).
std::vector<uint64_t> RequiredCatalog();
std::string Status(); // cold path only
} // namespace utpp::bodyhelperruntime
