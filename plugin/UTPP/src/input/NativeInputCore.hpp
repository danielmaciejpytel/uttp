// UTPP native locomotion input (vehicle approach walk): places of the game and pure logic, no Windows / RED4ext dependency
// (offline-testable; tests/NativeInputTest.cpp runs the checks on copies of the game executables).
//
// What this covers: the function-level hook on the engine's per-frame player locomotion input reader (called from exactly one
// place). The reader fetches MoveX / MoveY from the input snapshot, clamps the vector to unit length, stores it at this+0x90 /
// this+0x94, writes the anim variables LocomotionInputDirectionX / Y and mirrors the vector into a per-player record
// (+0xAC / +0xB0). The script natives that the move override feeds (GetActionValue / GetInputHeading) never pass through it,
// which is why V did not move during the first approach test (the PSM and the motion matching followed the override, the
// capsule did not).
//
// Per code layout (GameBuild.hpp) this header holds the anchors, the pieces of code that are compared (kPieces: expected bytes,
// the relative fields that a new link changes, and what each of them has to point at) and Check(), which finds every address
// and runs the comparison. Four parts, each all-or-nothing:
//   Table   the member-native handler table, its registration counter and the dispatcher that indexes it (the natives slot swap)
//   Reader  the reader, its single caller, the early-out tests and the stores to this+0x90 / +0x94 (the hook)
//   Anim    the anim variable rewrite. 2.50: the game's setter function is called. 2.51: the setter is inlined in the reader;
//           the module updates the existing entry itself (SetAnimVar in Locomotion.cpp) with the same steps
//   Mirror  the obstacle record mirror. 2.50: a hook on the leaf that the reader calls. 2.51: the leaf is inlined in the reader
//           tail; the module writes the record after the reader returned, with the same lookup
// Reader is required for Anim and Mirror to be used; Anim and Mirror stay optional exactly as before.
//
// Arming: a time-limited arm flag. The detour overwrites the hardware vector only while armed AND the move override is live; a
// stale arm can never stick (TTL <= kMaxArmTtlSec).
// ClampUnit: the unit-length clamp of the override vector (same rule as the reader's own clamp).
//
// That the capsule translation consumes +0x90 / +0x94 (or the anim variables) is NOT proven by the bytes: the first armed run
// decides it (dpos in the approach tick log).
//
// Obstacle record mirror (climb / vault scan direction): the reader mirrors its vector into a per-player obstacle record
// (+0xAC / +0xB0) before it returns. The obstacle query (the consumer, see kPcObstacleQuery) reads that vector as a stick in the
// ENTITY frame and rotates the entity forward by it to get the climb / vault scan direction. With UTPP Locomotion V faces her
// movement direction while the stick stays camera-relative, so running toward the camera ((0,-1)) scanned behind V and no
// vault / climb was found. While Locomotion is active and |v| >= the deadzone (the same rule FilterAxis applies for the
// scripts) the record gets (0, min(|v|, 1)) instead; the reader's own +0x90 / +0x94 and the anim variables are never touched.

#pragma once

#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>

#include "../GameBuild.hpp"
#include "LocomotionCore.hpp"

namespace utpp::freemove::nativein
{
using gamebuild::Anchor;
using gamebuild::Bytes;
using gamebuild::Env;
using gamebuild::Exact;
using gamebuild::kLayouts;
using gamebuild::Masked;
using gamebuild::Selected;
using gamebuild::Site;

// ---- structure offsets (the same in both layouts; each is proven by the pieces below in every layout) ----
constexpr uint32_t kOffInputX = 0x90;                 // reader this+0x90: unit-clamped MoveX
constexpr uint32_t kOffInputY = 0x94;                 // reader this+0x94: unit-clamped MoveY
constexpr uint32_t kOffSub = 0x30;                    // embedded sub-object (vtable slot 0 / 1 used by the reader)
constexpr uint32_t kOffSubField = 0x10;               // slot-0 result +0x10 != 0 selects the snapshot (stick) branch
constexpr uint32_t kOffHeadObj = 0x38;                // slot-0 result +0x38: the referenced object (null = the reader bails out)
constexpr uint32_t kOffHeadRef = 0x40;                // slot-0 result +0x40: ref block whose first int is the strong count (0 = bail)
constexpr uint32_t kOffHeadSystemOwner = 0x28;        // slot-0 result +0x28: object whose vtable +0x1E0 returns the record system
constexpr uint32_t kVtableOffRecordSystem = 0x1E0;    // vtable offset of that call
constexpr uint32_t kOffContainerPtr = 0x58;           // slot-1 result +0x58 -> anim variable block
constexpr uint32_t kOffContainerAdd = 0xC060;         // + this = the anim variable container
constexpr uint32_t kOffAnimCount = 0xC00;             // container +0xC00: number of entries (at most kAnimMaxEntries)
constexpr uint32_t kAnimMaxEntries = 0x80;
constexpr uint32_t kAnimEntrySize = 0x18;             // entry: vtable at +0, key at +8, value at +0x10
constexpr uint32_t kOffAnimEntryKey = 8;
constexpr uint32_t kAnimEntrySetSlot = 3;             // entry vtable slot 3: store the float value (entry, value)
constexpr uint32_t kOffRecordX = 0xAC;
constexpr uint32_t kOffRecordY = 0xB0;
constexpr uint64_t kHashMoveX = 0xE386BCF96B1AB2A4ull;
constexpr uint64_t kHashMoveY = 0xE386BDF96B1AB457ull;
constexpr size_t kDispatcherScanBytes = 0x130;        // the part of the dispatcher that the table read is searched in

constexpr double kMaxArmTtlSec = 0.5;

// ---- anchors: functions and data of the game with an entry in the game's address table ----
// RVAs: 2.50, 2.51; 0 = not a separate object in that layout (inlined).
inline constexpr Anchor kFnReader{0xB4821DBAu, {0x6485E0, 0x36A00D0}};
inline constexpr Anchor kFnReaderCaller{0xA01C29C4u, {0x649170, 0x369FC40}};
inline constexpr Anchor kFnActionValue{0xBD6B2790u, {0x648778, 0x2316340}};
inline constexpr Anchor kFnInputLookup{0xD56111B9u, {0x648ECC, 0x0}};
inline constexpr Anchor kFnAnimSet{0xB4B15C14u, {0xB12138, 0x0}};
inline constexpr Anchor kFnRecordMirror{0xD8FB22D8u, {0x648EF8, 0x0}};
inline constexpr Anchor kFnRecordLookup{0xAB1C224Cu, {0x648F68, 0x1DCC730}};
inline constexpr Anchor kFnObstacleQuery{0x0CEA15E5u, {0x7A80C4, 0x1DCAF70}};
inline constexpr Anchor kDataAnimKeyX{0x2CD81BCBu, {0x41D74A0, 0x5494228}};
inline constexpr Anchor kDataAnimKeyY{0x2D061BCCu, {0x41D74A8, 0x5494230}};
inline constexpr Anchor kDataAnimEntryVtable{0xA28E1132u, {0x3639B68, 0x4739EB8}};
inline constexpr Anchor kDataFloatOne{0x287D0464u, {0x37B9D30, 0x49FF494}};
inline constexpr Anchor kDataMemberHandlers{0x5A7D28A9u, {0x3B7BD30, 0x4F81E30}};
inline constexpr Anchor kDataStaticHandlers{0x39532858u, {0x3B3BD30, 0x4F41E30}};
inline constexpr Anchor kDataHandlerCount{0xF4D5130Cu, {0x3BBBD30, 0x4F41BC4}};
inline constexpr Anchor kFnDispatcher{0xA3961FF0u, {0x278C10, 0x30C740}};
inline constexpr Anchor kFnMemberFunctionCtor{0x602D29F3u, {0x6BECE4, 0x30DFF0}};
inline constexpr Anchor kDataMemberFunctionVtable{0xD9550C55u, {0x3074A78, 0x4416FB8}};

// ---- pieces of code ----
// A relative field inside a piece: where it points has to be the given place. Rel32 = the 4 bytes of a call / jmp / jcc target
// or of a RIP-relative operand (no immediate follows the field); ImageBase = a RIP-relative operand that yields the image base;
// ImageRva = a 32-bit displacement that is image-relative (not RIP-relative) and holds the RVA of the place.
enum class RelKind : uint8_t
{
    Rel32,
    ImageBase,
    ImageRva,
};

struct Rel
{
    uint16_t off; // of the 4-byte field inside the piece
    RelKind kind;
    Site target;
};

enum class Group : uint8_t
{
    Reader,
    Anim,
    Mirror,
    Table,
};

// Expected code at a place of the game, per layout. Masked bytes are exactly the relative fields listed in rels. A layout
// without bytes does not have the piece.
struct Piece
{
    const char* name;
    Group group;
    Site site;
    Bytes bytes[kLayouts];
    const Rel* rels[kLayouts];
    uint8_t relCount[kLayouts];
};

// In the GetActionValue handler: the snapshot is fetched from the handler context (+0x98) and the key lookup is called.
inline constexpr uint8_t kHandlerLookupCall250[] = {
    0x48, 0x8B, 0x8F, 0x98, 0x00, 0x00, 0x00, 0x48, 0x85, 0xC9, 0x74, 0x0A, 0x48, 0x8B, 0x54, 0x24,
    0x30, 0xE8, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kHandlerLookupCallMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kHandlerLookupCallRel250[] = {
    {18, RelKind::Rel32, Site{kFnInputLookup, {0x0, 0}}}};

inline constexpr Piece kPcHandlerLookupCall{"GetActionValue handler lookup call", Group::Reader, Site{kFnActionValue, {0x57, 0x0}},
                          {Masked(kHandlerLookupCall250, kHandlerLookupCallMask250), Bytes{}},
                          {kHandlerLookupCallRel250, nullptr}, {1, 0}};


// The input snapshot lookup (key -> float) that the reader calls: array at +8, count at +0x14, 0x30-byte entries.
inline constexpr uint8_t kInputLookup250[] = {
    0x48, 0x8B, 0x41, 0x08, 0x8B, 0x49, 0x14, 0x48, 0x8D, 0x0C, 0x49, 0x48, 0xC1, 0xE1, 0x04};

inline constexpr Piece kPcInputLookup{"input snapshot lookup", Group::Reader, Site{kFnInputLookup, {0x0, 0x0}},
                          {Exact(kInputLookup250), Bytes{}},
                          {nullptr, nullptr}, {0, 0}};


// The GetActionValue handler with the key lookup inlined: the same snapshot layout (+0x98 context, array +8, count +0x14, stride 0x30, key +0, float +0xC).
inline constexpr uint8_t kActionValueBody251[] = {
    0x48, 0x89, 0x5C, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24, 0x18, 0x57, 0x48, 0x83, 0xEC, 0x20, 0xFE,
    0x42, 0x62, 0x4C, 0x8D, 0x15, 0x00, 0x00, 0x00, 0x00, 0x33, 0xC0, 0x49, 0x8B, 0xF0, 0x48, 0x89,
    0x44, 0x24, 0x30, 0x4C, 0x8D, 0x44, 0x24, 0x30, 0x48, 0x89, 0x42, 0x30, 0x48, 0x8B, 0xF9, 0x48,
    0x8B, 0x4A, 0x40, 0x48, 0x8B, 0xDA, 0x48, 0x89, 0x42, 0x38, 0x48, 0x8B, 0x02, 0x44, 0x0F, 0xB6,
    0x08, 0x48, 0xFF, 0xC0, 0x48, 0x89, 0x02, 0x41, 0x8B, 0xC1, 0x45, 0x33, 0xC9, 0x41, 0xFF, 0x14,
    0xC2, 0x48, 0xFF, 0x03, 0x0F, 0x57, 0xC0, 0x48, 0x8B, 0x8F, 0x98, 0x00, 0x00, 0x00, 0x48, 0x85,
    0xC9, 0x74, 0x32, 0x48, 0x8B, 0x41, 0x08, 0x8B, 0x49, 0x14, 0x48, 0x8D, 0x0C, 0x49, 0x48, 0xC1,
    0xE1, 0x04, 0x48, 0x03, 0xC8, 0x48, 0x3B, 0xC1, 0x74, 0x1B, 0x48, 0x8B, 0x54, 0x24, 0x30, 0x90,
    0x48, 0x39, 0x10, 0x74, 0x0B, 0x48, 0x83, 0xC0, 0x30, 0x48, 0x3B, 0xC1, 0x75, 0xF2, 0xEB, 0x05,
    0xF3, 0x0F, 0x10, 0x40, 0x0C, 0x48, 0x85, 0xF6, 0x74, 0x04, 0xF3, 0x0F, 0x11, 0x06, 0x48, 0x8B,
    0x5C, 0x24, 0x38, 0x48, 0x8B, 0x74, 0x24, 0x40, 0x48, 0x83, 0xC4, 0x20, 0x5F, 0xC3};

inline constexpr uint8_t kActionValueBodyMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kActionValueBodyRel251[] = {
    {21, RelKind::Rel32, Site{kDataStaticHandlers, {0, 0x0}}}};

inline constexpr Piece kPcActionValueBody{"GetActionValue handler", Group::Reader, Site{kFnActionValue, {0x0, 0x0}},
                          {Bytes{}, Masked(kActionValueBody251, kActionValueBodyMask251)},
                          {nullptr, kActionValueBodyRel251}, {0, 1}};


// Reader prologue: the leading bytes have no RIP-relative operand and no branch, so a standard entry hook is valid.
inline constexpr uint8_t kReaderPrologue250[] = {
    0x48, 0x8B, 0xC4, 0x48, 0x89, 0x58, 0x08, 0x48, 0x89, 0x68, 0x10, 0x48, 0x89, 0x70, 0x18, 0x57,
    0x48, 0x83, 0xEC, 0x40};

inline constexpr uint8_t kReaderPrologue251[] = {
    0x48, 0x89, 0x74, 0x24, 0x18, 0x57, 0x48, 0x83, 0xEC, 0x40, 0x48, 0x8B, 0x41, 0x30, 0x48, 0x8B,
    0xF9, 0x48, 0x83, 0xC1, 0x30, 0xFF, 0x10};

inline constexpr Piece kPcReaderPrologue{"reader prologue", Group::Reader, Site{kFnReader, {0x0, 0x0}},
                          {Exact(kReaderPrologue250), Exact(kReaderPrologue251)},
                          {nullptr, nullptr}, {0, 0}};


// Reader early-out: sub = this+0x30; head = sub.vtable[0](sub); leaves when [head+0x40] is null or the strong count it points to is 0.
inline constexpr uint8_t kReaderGuardA250[] = {
    0x48, 0x8D, 0x59, 0x30, 0x0F, 0x29, 0x70, 0xE8, 0x48, 0x8B, 0x03, 0x48, 0x8B, 0xF1, 0x48, 0x8B,
    0xCB, 0xFF, 0x10, 0x0F, 0x57, 0xC0, 0x4C, 0x8B, 0xC0, 0xF3, 0x0F, 0x7F, 0x44, 0x24, 0x20, 0x48,
    0x8B, 0x40, 0x40, 0x48, 0x85, 0xC0, 0x0F, 0x84, 0x18, 0x01, 0x00, 0x00, 0x8B, 0x00, 0x85, 0xC0,
    0x0F, 0x84, 0x0E, 0x01, 0x00, 0x00};

inline constexpr uint8_t kReaderGuardA251[] = {
    0x48, 0x8B, 0x41, 0x30, 0x48, 0x8B, 0xF9, 0x48, 0x83, 0xC1, 0x30, 0xFF, 0x10, 0x4C, 0x8B, 0xC0,
    0x0F, 0x57, 0xC0, 0xF3, 0x0F, 0x7F, 0x44, 0x24, 0x20, 0x48, 0x8B, 0x40, 0x40, 0x48, 0x85, 0xC0,
    0x0F, 0x84, 0x00, 0x00, 0x00, 0x00, 0x8B, 0x00, 0x85, 0xC0, 0x0F, 0x84, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderGuardAMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderGuardARel251[] = {
    {34, RelKind::Rel32, Site{kFnReader, {0, 0x335}}},
    {44, RelKind::Rel32, Site{kFnReader, {0, 0x335}}}};

inline constexpr Piece kPcReaderGuardA{"reader early-out (head / ref block test)", Group::Reader, Site{kFnReader, {0x14, 0xa}},
                          {Exact(kReaderGuardA250), Masked(kReaderGuardA251, kReaderGuardAMask251)},
                          {nullptr, kReaderGuardARel251}, {0, 2}};


// Reader early-out: the reference is taken (compare-exchange on the strong count) and [head+0x38] must be non-null.
inline constexpr uint8_t kReaderGuardB250[] = {
    0x49, 0x8B, 0x50, 0x40, 0x8D, 0x48, 0x01, 0xF0, 0x0F, 0xB1, 0x0A, 0x49, 0x8B, 0x40, 0x40, 0x0F,
    0x85, 0x2A, 0x01, 0x00, 0x00, 0x48, 0x89, 0x44, 0x24, 0x28, 0x49, 0x8B, 0x40, 0x38, 0x48, 0x89,
    0x44, 0x24, 0x20, 0x48, 0x85, 0xC0, 0x0F, 0x84, 0xE2, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderGuardB251[] = {
    0x49, 0x8B, 0x50, 0x40, 0x8D, 0x48, 0x01, 0xF0, 0x0F, 0xB1, 0x0A, 0x49, 0x8B, 0x40, 0x40, 0x74,
    0x0B, 0x8B, 0x00, 0x85, 0xC0, 0x75, 0xE9, 0xE9, 0x00, 0x00, 0x00, 0x00, 0x48, 0x89, 0x6C, 0x24,
    0x58, 0x49, 0x8B, 0x68, 0x38, 0x48, 0x89, 0x44, 0x24, 0x28, 0x48, 0x89, 0x6C, 0x24, 0x20, 0x48,
    0x85, 0xED, 0x0F, 0x84, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderGuardBMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderGuardBRel251[] = {
    {24, RelKind::Rel32, Site{kFnReader, {0, 0x335}}},
    {52, RelKind::Rel32, Site{kFnReader, {0, 0x330}}}};

inline constexpr Piece kPcReaderGuardB{"reader early-out (ref take / object test)", Group::Reader, Site{kFnReader, {0x4a, 0x40}},
                          {Exact(kReaderGuardB250), Masked(kReaderGuardB251, kReaderGuardBMask251)},
                          {nullptr, kReaderGuardBRel251}, {0, 2}};


// The only call of the reader (mov rcx,this; call reader; mov rcx,[this+0xD8]; test rcx,rcx). Only callee-saved registers are used after it.
inline constexpr uint8_t kReaderCaller250[] = {
    0x48, 0x8B, 0xCE, 0xE8, 0x00, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x8E, 0xD8, 0x00, 0x00, 0x00, 0x48,
    0x85, 0xC9};

inline constexpr uint8_t kReaderCallerMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF};

inline constexpr Rel kReaderCallerRel250[] = {
    {4, RelKind::Rel32, Site{kFnReader, {0x0, 0}}}};

inline constexpr uint8_t kReaderCaller251[] = {
    0x48, 0x8B, 0xCF, 0xE8, 0x00, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x8F, 0xD8, 0x00, 0x00, 0x00, 0x48,
    0x85, 0xC9};

inline constexpr uint8_t kReaderCallerMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF};

inline constexpr Rel kReaderCallerRel251[] = {
    {4, RelKind::Rel32, Site{kFnReader, {0, 0x0}}}};

inline constexpr Piece kPcReaderCaller{"reader caller site", Group::Reader, Site{kFnReaderCaller, {0x3f, 0x43}},
                          {Masked(kReaderCaller250, kReaderCallerMask250), Masked(kReaderCaller251, kReaderCallerMask251)},
                          {kReaderCallerRel250, kReaderCallerRel251}, {1, 1}};


// MoveX lookup in the snapshot (CName hash immediate) inside the reader.
inline constexpr uint8_t kReaderMoveX250[] = {
    0x48, 0xBA, 0xA4, 0xB2, 0x1A, 0x6B, 0xF9, 0xBC, 0x86, 0xE3, 0x49, 0x8B, 0xC8, 0xE8, 0x00, 0x00,
    0x00, 0x00};

inline constexpr uint8_t kReaderMoveXMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00,
    0x00, 0x00};

inline constexpr Rel kReaderMoveXRel250[] = {
    {14, RelKind::Rel32, Site{kFnInputLookup, {0x0, 0}}}};

inline constexpr uint8_t kReaderMoveX251[] = {
    0x48, 0x8B, 0x42, 0x08, 0x0F, 0x57, 0xED, 0x8B, 0x4A, 0x14, 0x48, 0x8D, 0x0C, 0x49, 0x48, 0xC1,
    0xE1, 0x04, 0x48, 0x03, 0xC8, 0x48, 0x3B, 0xC1, 0x74, 0x24, 0x49, 0xB8, 0xA4, 0xB2, 0x1A, 0x6B,
    0xF9, 0xBC, 0x86, 0xE3, 0x0F, 0x1F, 0x84, 0x00, 0x00, 0x00, 0x00, 0x00, 0x4C, 0x39, 0x00, 0x0F,
    0x84, 0x00, 0x00, 0x00, 0x00, 0x48, 0x83, 0xC0, 0x30, 0x48, 0x3B, 0xC1, 0x75, 0xEE};

inline constexpr uint8_t kReaderMoveXMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kReaderMoveXRel251[] = {
    {49, RelKind::Rel32, Site{kFnReader, {0, 0x26e}}}};

inline constexpr Piece kPcReaderMoveX{"reader MoveX lookup site", Group::Reader, Site{kFnReader, {0x8b, 0x94}},
                          {Masked(kReaderMoveX250, kReaderMoveXMask250), Masked(kReaderMoveX251, kReaderMoveXMask251)},
                          {kReaderMoveXRel250, kReaderMoveXRel251}, {1, 1}};


// MoveX store to this+0x90, then the MoveY lookup (CName hash immediate) inside the reader.
inline constexpr uint8_t kReaderMoveY250[] = {
    0x48, 0x8D, 0xBE, 0x90, 0x00, 0x00, 0x00, 0x48, 0xBA, 0x57, 0xB4, 0x1A, 0x6B, 0xF9, 0xBD, 0x86,
    0xE3, 0xF3, 0x0F, 0x11, 0x17, 0x49, 0x8B, 0xC8, 0xE8, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderMoveYMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderMoveYRel250[] = {
    {25, RelKind::Rel32, Site{kFnInputLookup, {0x0, 0}}}};

inline constexpr uint8_t kReaderMoveY251[] = {
    0x0F, 0x28, 0xC5, 0xF3, 0x0F, 0x11, 0x87, 0x90, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x42, 0x08, 0x8B,
    0x4A, 0x14, 0x48, 0x8D, 0x0C, 0x49, 0x48, 0xC1, 0xE1, 0x04, 0x48, 0x03, 0xC8, 0x48, 0x3B, 0xC1,
    0x74, 0x1E, 0x48, 0xBA, 0x57, 0xB4, 0x1A, 0x6B, 0xF9, 0xBD, 0x86, 0xE3, 0x66, 0x90, 0x48, 0x39,
    0x10, 0x0F, 0x84, 0x00, 0x00, 0x00, 0x00, 0x48, 0x83, 0xC0, 0x30, 0x48, 0x3B, 0xC1, 0x75, 0xEE};

inline constexpr uint8_t kReaderMoveYMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kReaderMoveYRel251[] = {
    {51, RelKind::Rel32, Site{kFnReader, {0, 0x278}}}};

inline constexpr Piece kPcReaderMoveY{"reader MoveY lookup site", Group::Reader, Site{kFnReader, {0xa0, 0xd2}},
                          {Masked(kReaderMoveY250, kReaderMoveYMask250), Masked(kReaderMoveY251, kReaderMoveYMask251)},
                          {kReaderMoveYRel250, kReaderMoveYRel251}, {1, 1}};


// The store of MoveY to this+0x94.
inline constexpr uint8_t kReaderStoreY250[] = {
    0xF3, 0x0F, 0x11, 0x86, 0x94, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderStoreY251[] = {
    0x0F, 0x28, 0xC5, 0xF3, 0x0F, 0x10, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x0F, 0x28, 0xD8, 0xF3, 0x0F,
    0x11, 0x87, 0x94, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderStoreYMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kReaderStoreYRel251[] = {
    {7, RelKind::Rel32, Site{kDataFloatOne, {0, 0x0}}}};

inline constexpr Piece kPcReaderStoreY{"reader +0x94 store", Group::Reader, Site{kFnReader, {0xc8, 0x112}},
                          {Exact(kReaderStoreY250), Masked(kReaderStoreY251, kReaderStoreYMask251)},
                          {nullptr, kReaderStoreYRel251}, {0, 1}};


// MoveX found in the snapshot: the float at entry+0xC is the value, then the reader continues with the +0x90 store.
inline constexpr uint8_t kReaderFoundX251[] = {
    0xF3, 0x0F, 0x10, 0x40, 0x0C, 0xE9, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderFoundXMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderFoundXRel251[] = {
    {6, RelKind::Rel32, Site{kFnReader, {0, 0xd5}}}};

inline constexpr Piece kPcReaderFoundX{"reader MoveX found block", Group::Reader, Site{kFnReader, {0x0, 0x26e}},
                          {Bytes{}, Masked(kReaderFoundX251, kReaderFoundXMask251)},
                          {nullptr, kReaderFoundXRel251}, {0, 1}};


// MoveY found in the snapshot: the float at entry+0xC is the value.
inline constexpr uint8_t kReaderFoundY251[] = {
    0xF3, 0x0F, 0x10, 0x40, 0x0C, 0xE9, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderFoundYMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderFoundYRel251[] = {
    {6, RelKind::Rel32, Site{kFnReader, {0, 0x115}}}};

inline constexpr Piece kPcReaderFoundY{"reader MoveY found block", Group::Reader, Site{kFnReader, {0x0, 0x278}},
                          {Bytes{}, Masked(kReaderFoundY251, kReaderFoundYMask251)},
                          {nullptr, kReaderFoundYRel251}, {0, 1}};


// Branch of the reader: head+0x10 (the snapshot) non-null takes the stick path, null the path that reads the anim variables back.
inline constexpr uint8_t kReaderStickBranch250[] = {
    0x48, 0x8B, 0x03, 0x48, 0x8B, 0xCB, 0xFF, 0x10, 0x4C, 0x8B, 0x40, 0x10, 0x4D, 0x85, 0xC0, 0x0F,
    0x84};

inline constexpr uint8_t kReaderStickBranch251[] = {
    0x48, 0x8B, 0x47, 0x30, 0x48, 0x8D, 0x4F, 0x30, 0x48, 0x89, 0x5C, 0x24, 0x50, 0xFF, 0x10, 0x48,
    0x8B, 0x50, 0x10, 0x48, 0x85, 0xD2, 0x0F, 0x84, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderStickBranchMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderStickBranchRel251[] = {
    {24, RelKind::Rel32, Site{kFnReader, {0, 0x29b}}}};

inline constexpr Piece kPcReaderStickBranch{"stick branch selector", Group::Anim, Site{kFnReader, {0x76, 0x78}},
                          {Exact(kReaderStickBranch250), Masked(kReaderStickBranch251, kReaderStickBranchMask251)},
                          {nullptr, kReaderStickBranchRel251}, {0, 1}};


// Anim variable X: owner = sub.vtable[1](sub); container = [owner+0x58]+0xC060; the key is the global CName hash.
inline constexpr uint8_t kReaderAnimX250[] = {
    0x48, 0x8B, 0x03, 0x48, 0x8B, 0xCB, 0xFF, 0x50, 0x08, 0xF3, 0x0F, 0x10, 0x0F, 0x41, 0xB0, 0x01,
    0x48, 0x8B, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x4C, 0x8B, 0x48, 0x58, 0x49, 0x81, 0xC1, 0x60, 0xC0,
    0x00, 0x00, 0xE8, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderAnimXMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderAnimXRel250[] = {
    {19, RelKind::Rel32, Site{kDataAnimKeyX, {0x0, 0}}},
    {35, RelKind::Rel32, Site{kFnAnimSet, {0x0, 0}}}};

inline constexpr uint8_t kReaderAnimX251[] = {
    0x48, 0x8B, 0x47, 0x30, 0x48, 0x8D, 0x4F, 0x30, 0xFF, 0x50, 0x08, 0xF3, 0x0F, 0x10, 0x87, 0x90,
    0x00, 0x00, 0x00, 0x48, 0x8D, 0x1D, 0x00, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x15, 0x00, 0x00, 0x00,
    0x00, 0x4C, 0x8B, 0x40, 0x58, 0x49, 0x81, 0xC0, 0x60, 0xC0, 0x00, 0x00, 0x49, 0x8B, 0xC8, 0x45,
    0x8B, 0x88, 0x00, 0x0C, 0x00, 0x00, 0x4B, 0x8D, 0x04, 0x49, 0x49, 0x8D, 0x04, 0xC0, 0x4C, 0x3B,
    0xC0, 0x74, 0x13, 0x48, 0x39, 0x51, 0x08, 0x0F, 0x84, 0x00, 0x00, 0x00, 0x00, 0x48, 0x83, 0xC1,
    0x18, 0x48, 0x3B, 0xC8, 0x75, 0xED};

inline constexpr uint8_t kReaderAnimXMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00,
    0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kReaderAnimXRel251[] = {
    {22, RelKind::Rel32, Site{kDataAnimEntryVtable, {0, 0x0}}},
    {29, RelKind::Rel32, Site{kDataAnimKeyX, {0, 0x0}}},
    {73, RelKind::Rel32, Site{kFnReader, {0, 0x282}}}};

inline constexpr Piece kPcReaderAnimX{"anim variable X block", Group::Anim, Site{kFnReader, {0xe1, 0x172}},
                          {Masked(kReaderAnimX250, kReaderAnimXMask250), Masked(kReaderAnimX251, kReaderAnimXMask251)},
                          {kReaderAnimXRel250, kReaderAnimXRel251}, {2, 3}};


// Anim variable Y: same owner / container chain, value from this+0x94.
inline constexpr uint8_t kReaderAnimY250[] = {
    0x48, 0x8B, 0x03, 0x48, 0x8B, 0xCB, 0xFF, 0x50, 0x08, 0xF3, 0x0F, 0x10, 0x8E, 0x94, 0x00, 0x00,
    0x00, 0x41, 0xB0, 0x01, 0x48, 0x8B, 0x0D, 0x00, 0x00, 0x00, 0x00, 0x4C, 0x8B, 0x48, 0x58, 0x49,
    0x81, 0xC1, 0x60, 0xC0, 0x00, 0x00, 0xE8, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderAnimYMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderAnimYRel250[] = {
    {23, RelKind::Rel32, Site{kDataAnimKeyY, {0x0, 0}}},
    {39, RelKind::Rel32, Site{kFnAnimSet, {0x0, 0}}}};

inline constexpr uint8_t kReaderAnimY251[] = {
    0x48, 0x8B, 0x47, 0x30, 0x48, 0x8D, 0x4F, 0x30, 0xFF, 0x50, 0x08, 0xF3, 0x0F, 0x10, 0x87, 0x94,
    0x00, 0x00, 0x00, 0x48, 0x8B, 0x15, 0x00, 0x00, 0x00, 0x00, 0x4C, 0x8B, 0x40, 0x58, 0x49, 0x81,
    0xC0, 0x60, 0xC0, 0x00, 0x00, 0x49, 0x8B, 0xC8, 0x45, 0x8B, 0x88, 0x00, 0x0C, 0x00, 0x00, 0x4B,
    0x8D, 0x04, 0x49, 0x49, 0x8D, 0x04, 0xC0, 0x4C, 0x3B, 0xC0, 0x74, 0x12, 0x0F, 0x1F, 0x00, 0x48,
    0x39, 0x51, 0x08, 0x74, 0x5A, 0x48, 0x83, 0xC1, 0x18, 0x48, 0x3B, 0xC8, 0x75, 0xF1};

inline constexpr uint8_t kReaderAnimYMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kReaderAnimYRel251[] = {
    {22, RelKind::Rel32, Site{kDataAnimKeyY, {0, 0x0}}}};

inline constexpr Piece kPcReaderAnimY{"anim variable Y block", Group::Anim, Site{kFnReader, {0x108, 0x1f1}},
                          {Masked(kReaderAnimY250, kReaderAnimYMask250), Masked(kReaderAnimY251, kReaderAnimYMask251)},
                          {kReaderAnimYRel250, kReaderAnimYRel251}, {2, 1}};


// The anim variable setter the reader calls (key, value, flag, container).
inline constexpr uint8_t kAnimSetPrologue250[] = {
    0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x41, 0x8B, 0x91, 0x00, 0x0C, 0x00, 0x00, 0x48, 0x8B, 0xC1};

inline constexpr Piece kPcAnimSetPrologue{"anim variable setter prologue", Group::Anim, Site{kFnAnimSet, {0x0, 0x0}},
                          {Exact(kAnimSetPrologue250), Bytes{}},
                          {nullptr, nullptr}, {0, 0}};


// Inlined setter, append path: count at container+0xC00 (at most 0x80), entries of 0x18 bytes {vtable, key at +8, value at +0x10}.
inline constexpr uint8_t kReaderAnimAppend251[] = {
    0x41, 0x81, 0xF9, 0x80, 0x00, 0x00, 0x00, 0x74, 0x20, 0x41, 0x8D, 0x41, 0x01, 0x48, 0x8D, 0x0C,
    0x40, 0x41, 0x89, 0x80, 0x00, 0x0C, 0x00, 0x00, 0xF3, 0x41, 0x0F, 0x11, 0x44, 0xC8, 0xF8, 0x49,
    0x89, 0x5C, 0xC8, 0xE8, 0x49, 0x89, 0x54, 0xC8, 0xF0};

inline constexpr Piece kPcReaderAnimAppend{"anim variable append path", Group::Anim, Site{kFnReader, {0x0, 0x1c8}},
                          {Bytes{}, Exact(kReaderAnimAppend251)},
                          {nullptr, nullptr}, {0, 0}};


// Inlined setter, update path of X: entry.vtable[3](entry, value), then the Y block.
inline constexpr uint8_t kReaderAnimFoundX251[] = {
    0x48, 0x8B, 0x01, 0x0F, 0x28, 0xC8, 0xFF, 0x50, 0x18, 0xE9, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kReaderAnimFoundXMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kReaderAnimFoundXRel251[] = {
    {10, RelKind::Rel32, Site{kFnReader, {0, 0x1f1}}}};

inline constexpr Piece kPcReaderAnimFoundX{"anim variable X update path", Group::Anim, Site{kFnReader, {0x0, 0x282}},
                          {Bytes{}, Masked(kReaderAnimFoundX251, kReaderAnimFoundXMask251)},
                          {nullptr, kReaderAnimFoundXRel251}, {0, 1}};


// Inlined setter, update path of Y: entry.vtable[3](entry, value), then the record mirror tail.
inline constexpr uint8_t kReaderAnimFoundY251[] = {
    0x48, 0x8B, 0x01, 0x0F, 0x28, 0xC8, 0xFF, 0x50, 0x18, 0xEB, 0x4D};

inline constexpr Piece kPcReaderAnimFoundY{"anim variable Y update path", Group::Anim, Site{kFnReader, {0x0, 0x290}},
                          {Bytes{}, Exact(kReaderAnimFoundY251)},
                          {nullptr, nullptr}, {0, 0}};


// Leaf that mirrors the vector into the per-player record: rec = lookup(system, handle); rec+0xB0 = v[1]; rec+0xAC = v[0].
inline constexpr uint8_t kMirrorLeaf250[] = {
    0x40, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x49, 0x8B, 0xD8, 0xE8, 0x00, 0x00, 0x00, 0x00, 0x48, 0x85,
    0xC0, 0x74, 0x15, 0xF3, 0x0F, 0x10, 0x43, 0x04, 0x8B, 0x0B, 0xF3, 0x0F, 0x11, 0x80, 0xB0, 0x00,
    0x00, 0x00, 0x89, 0x88, 0xAC, 0x00, 0x00, 0x00, 0x48, 0x83, 0xC4, 0x20, 0x5B, 0xC3};

inline constexpr uint8_t kMirrorLeafMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kMirrorLeafRel250[] = {
    {10, RelKind::Rel32, Site{kFnRecordLookup, {0x0, 0}}}};

inline constexpr Piece kPcMirrorLeaf{"record mirror leaf", Group::Mirror, Site{kFnRecordMirror, {0x0, 0x0}},
                          {Masked(kMirrorLeaf250, kMirrorLeafMask250), Bytes{}},
                          {kMirrorLeafRel250, nullptr}, {1, 0}};


// Reader tail: head = sub.vtable[0](sub); system = head[+0x28].vtable[+0x1E0](); rec = record lookup(system, handle); the vector is stored at rec+0xAC / +0xB0.
inline constexpr uint8_t kMirrorTail250[] = {
    0x48, 0x8B, 0x03, 0x48, 0x8B, 0xCB, 0xFF, 0x10, 0x48, 0x8B, 0x48, 0x28, 0x48, 0x8B, 0x01, 0xFF,
    0x90, 0xE0, 0x01, 0x00, 0x00, 0x48, 0x8B, 0x54, 0x24, 0x20, 0x4C, 0x8B, 0xC7, 0x48, 0x8B, 0xC8,
    0xE8, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kMirrorTailMask250[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kMirrorTailRel250[] = {
    {33, RelKind::Rel32, Site{kFnRecordMirror, {0x0, 0}}}};

inline constexpr uint8_t kMirrorTail251[] = {
    0x48, 0x8B, 0x47, 0x30, 0x48, 0x8D, 0x4F, 0x30, 0xFF, 0x10, 0x48, 0x8B, 0x48, 0x28, 0x48, 0x8B,
    0x01, 0xFF, 0x90, 0xE0, 0x01, 0x00, 0x00, 0x48, 0x8B, 0xC8, 0x48, 0x8B, 0xD5, 0xE8, 0x00, 0x00,
    0x00, 0x00, 0x48, 0x8B, 0x5C, 0x24, 0x50, 0x48, 0x85, 0xC0, 0x74, 0x1C, 0xF3, 0x0F, 0x10, 0x87,
    0x94, 0x00, 0x00, 0x00, 0x8B, 0x8F, 0x90, 0x00, 0x00, 0x00, 0xF3, 0x0F, 0x11, 0x80, 0xB0, 0x00,
    0x00, 0x00, 0x89, 0x88, 0xAC, 0x00, 0x00, 0x00};

inline constexpr uint8_t kMirrorTailMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00,
    0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kMirrorTailRel251[] = {
    {30, RelKind::Rel32, Site{kFnRecordLookup, {0, 0x0}}}};

inline constexpr Piece kPcMirrorTail{"record mirror call site", Group::Mirror, Site{kFnReader, {0x133, 0x2e8}},
                          {Masked(kMirrorTail250, kMirrorTailMask250), Masked(kMirrorTail251, kMirrorTailMask251)},
                          {kMirrorTailRel250, kMirrorTailRel251}, {1, 1}};


// Record lookup: record array at system+0xF0, count at system+0x170, 16-byte entries.
inline constexpr uint8_t kRecordLookup250[] = {
    0x48, 0x89, 0x54, 0x24, 0x10, 0x53, 0x48, 0x83, 0xEC, 0x20, 0x48, 0x85, 0xD2, 0x74, 0x47, 0x48,
    0x8D, 0x99, 0xF0, 0x00, 0x00, 0x00};

inline constexpr uint8_t kRecordLookup251[] = {
    0x48, 0x89, 0x5C, 0x24, 0x20, 0x55, 0x48, 0x83, 0xEC, 0x30, 0x48, 0x8B, 0xEA, 0x48, 0x85, 0xD2,
    0x0F, 0x84, 0x00, 0x00, 0x00, 0x00, 0x48, 0x89, 0x7C, 0x24, 0x48, 0x8B, 0xB9, 0x70, 0x01, 0x00,
    0x00, 0x48, 0xC1, 0xE7, 0x04, 0x4C, 0x89, 0x74, 0x24, 0x50, 0x4C, 0x8D, 0xB1, 0xF0, 0x00, 0x00,
    0x00, 0x49, 0x03, 0xFE, 0x49, 0x8B, 0xDE, 0x4C, 0x3B, 0xF7, 0x0F, 0x84, 0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kRecordLookupMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kRecordLookupRel251[] = {
    {18, RelKind::Rel32, Site{kFnRecordLookup, {0, 0xe7}}},
    {60, RelKind::Rel32, Site{kFnRecordLookup, {0, 0xbc}}}};

inline constexpr Piece kPcRecordLookup{"record lookup prologue", Group::Mirror, Site{kFnRecordLookup, {0x0, 0x0}},
                          {Exact(kRecordLookup250), Masked(kRecordLookup251, kRecordLookupMask251)},
                          {nullptr, kRecordLookupRel251}, {0, 2}};


// Consumer of the record: tests rec+0xAC / +0xB0 against zero before it builds the scan yaw.
inline constexpr uint8_t kObstacleQuery250[] = {
    0xF3, 0x41, 0x0F, 0x10, 0xA9, 0xAC, 0x00, 0x00, 0x00, 0x0F, 0x2E, 0xEE, 0x0F, 0x85, 0x14, 0x01,
    0x00, 0x00, 0x41, 0x0F, 0x2E, 0xB1, 0xB0, 0x00, 0x00, 0x00, 0x0F, 0x85, 0x06, 0x01, 0x00, 0x00};

inline constexpr uint8_t kObstacleQuery251[] = {
    0xF3, 0x0F, 0x10, 0x80, 0xAC, 0x00, 0x00, 0x00, 0x41, 0x0F, 0x2E, 0xC1, 0xF3, 0x44, 0x0F, 0x58,
    0xD2, 0x75, 0x0E, 0x44, 0x0F, 0x2E, 0x88, 0xB0, 0x00, 0x00, 0x00, 0x0F, 0x84, 0x00, 0x00, 0x00,
    0x00};

inline constexpr uint8_t kObstacleQueryMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00,
    0x00};

inline constexpr Rel kObstacleQueryRel251[] = {
    {29, RelKind::Rel32, Site{kFnObstacleQuery, {0, 0x2c0}}}};

inline constexpr Piece kPcObstacleQuery{"obstacle query record test", Group::Mirror, Site{kFnObstacleQuery, {0xb5, 0x1fc}},
                          {Exact(kObstacleQuery250), Masked(kObstacleQuery251, kObstacleQueryMask251)},
                          {nullptr, kObstacleQueryRel251}, {0, 1}};


// Start of rtti::Function::InternalCallNative: static branch indexes the static handler table by GetRegIndex (vtable slot 3).
inline constexpr uint8_t kDispatcherHead251[] = {
    0x48, 0x89, 0x5C, 0x24, 0x08, 0x48, 0x89, 0x6C, 0x24, 0x10, 0x48, 0x89, 0x74, 0x24, 0x18, 0x48,
    0x89, 0x7C, 0x24, 0x20, 0x41, 0x56, 0x48, 0x83, 0xEC, 0x30, 0x8B, 0x81, 0xA8, 0x00, 0x00, 0x00,
    0x49, 0x8B, 0xE8, 0xD1, 0xE8, 0x4C, 0x8B, 0xF2, 0x4C, 0x8B, 0xC9, 0xA8, 0x01, 0x74, 0x7A, 0x48,
    0x8B, 0x01, 0xFF, 0x50, 0x18, 0x8B, 0xC8, 0x48, 0x8D, 0x05, 0x00, 0x00, 0x00, 0x00, 0x48, 0x8B,
    0x9C, 0xC8, 0x00, 0x00, 0x00, 0x00, 0x48, 0x85, 0xDB, 0x0F, 0x84, 0x00, 0x00, 0x00, 0x00, 0x49,
    0x8B, 0x06, 0x49, 0x8B, 0xCE, 0xFF, 0x50, 0x10, 0x49, 0x8B, 0x16, 0x49, 0x8B, 0xCE, 0x48, 0x8B,
    0xF8, 0xFF, 0x52, 0x08};

inline constexpr uint8_t kDispatcherHeadMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF,
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kDispatcherHeadRel251[] = {
    {58, RelKind::ImageBase, Site{}},
    {66, RelKind::ImageRva, Site{kDataStaticHandlers, {0, 0x0}}},
    {75, RelKind::Rel32, Site{kFnDispatcher, {0, 0x11d}}}};

inline constexpr Piece kPcDispatcherHead{"native dispatcher head", Group::Table, Site{kFnDispatcher, {0x0, 0x0}},
                          {Bytes{}, Masked(kDispatcherHead251, kDispatcherHeadMask251)},
                          {nullptr, kDispatcherHeadRel251}, {0, 3}};


// Member branch of the dispatcher: GetRegIndex, then the member handler table indexed from the image base.
inline constexpr uint8_t kDispatcherMemberRead251[] = {
    0xFF, 0x50, 0x18, 0x8B, 0xC8, 0x48, 0x8D, 0x05, 0x00, 0x00, 0x00, 0x00, 0x48, 0x8B, 0xB4, 0xC8,
    0x00, 0x00, 0x00, 0x00};

inline constexpr uint8_t kDispatcherMemberReadMask251[] = {
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF,
    0x00, 0x00, 0x00, 0x00};

inline constexpr Rel kDispatcherMemberReadRel251[] = {
    {8, RelKind::ImageBase, Site{}},
    {16, RelKind::ImageRva, Site{kDataMemberHandlers, {0, 0x0}}}};

inline constexpr Piece kPcDispatcherMemberRead{"native dispatcher member table read", Group::Table, Site{kFnDispatcher, {0x0, 0xdf}},
                          {Bytes{}, Masked(kDispatcherMemberRead251, kDispatcherMemberReadMask251)},
                          {nullptr, kDispatcherMemberReadRel251}, {0, 2}};


// Constructor of a native member function: index = counter + 0xFF; counter incremented; table[index] = handler; regIndex = index.
inline constexpr uint8_t kMemberFunctionCtor251[] = {
    0x8B, 0x05, 0x00, 0x00, 0x00, 0x00, 0x4C, 0x8D, 0x05, 0x00, 0x00, 0x00, 0x00, 0x48, 0x8D, 0x0D,
    0x00, 0x00, 0x00, 0x00, 0x4C, 0x89, 0x9B, 0xF0, 0x00, 0x00, 0x00, 0x48, 0x89, 0x0B, 0x8D, 0x90,
    0xFF, 0x00, 0x00, 0x00, 0xFF, 0xC0, 0x89, 0x05, 0x00, 0x00, 0x00, 0x00, 0x48, 0x8B, 0x44, 0x24,
    0x50, 0x49, 0x89, 0x04, 0xD0, 0x48, 0x8B, 0xC3, 0x89, 0x93, 0xF8, 0x00, 0x00, 0x00};

inline constexpr uint8_t kMemberFunctionCtorMask251[] = {
    0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF,
    0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0x00, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF,
    0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

inline constexpr Rel kMemberFunctionCtorRel251[] = {
    {2, RelKind::Rel32, Site{kDataHandlerCount, {0, 0x0}}},
    {9, RelKind::Rel32, Site{kDataMemberHandlers, {0, 0x0}}},
    {16, RelKind::Rel32, Site{kDataMemberFunctionVtable, {0, 0x0}}},
    {40, RelKind::Rel32, Site{kDataHandlerCount, {0, 0x0}}}};

inline constexpr Piece kPcMemberFunctionCtor{"native member function constructor", Group::Table, Site{kFnMemberFunctionCtor, {0x0, 0x26}},
                          {Bytes{}, Masked(kMemberFunctionCtor251, kMemberFunctionCtorMask251)},
                          {nullptr, kMemberFunctionCtorRel251}, {0, 4}};
inline constexpr const Piece* kPieces[] = {
    &kPcHandlerLookupCall,
    &kPcInputLookup,
    &kPcActionValueBody,
    &kPcReaderPrologue,
    &kPcReaderGuardA,
    &kPcReaderGuardB,
    &kPcReaderCaller,
    &kPcReaderMoveX,
    &kPcReaderMoveY,
    &kPcReaderStoreY,
    &kPcReaderFoundX,
    &kPcReaderFoundY,
    &kPcReaderStickBranch,
    &kPcReaderAnimX,
    &kPcReaderAnimY,
    &kPcAnimSetPrologue,
    &kPcReaderAnimAppend,
    &kPcReaderAnimFoundX,
    &kPcReaderAnimFoundY,
    &kPcMirrorLeaf,
    &kPcMirrorTail,
    &kPcRecordLookup,
    &kPcObstacleQuery,
    &kPcDispatcherHead,
    &kPcDispatcherMemberRead,
    &kPcMemberFunctionCtor,
};

// Every anchor the module reads, for tests that fill the address table.
inline constexpr const Anchor* kAnchors[] = {
    &kFnReader,
    &kFnReaderCaller,
    &kFnActionValue,
    &kFnInputLookup,
    &kFnAnimSet,
    &kFnRecordMirror,
    &kFnRecordLookup,
    &kFnObstacleQuery,
    &kDataAnimKeyX,
    &kDataAnimKeyY,
    &kDataAnimEntryVtable,
    &kDataFloatOne,
    &kDataMemberHandlers,
    &kDataStaticHandlers,
    &kDataHandlerCount,
    &kFnDispatcher,
    &kFnMemberFunctionCtor,
    &kDataMemberFunctionVtable,
};

// ---- the check ----
// Result of Check(): where things are, and which parts of the module are proven on this game.
struct Addresses
{
    // Table
    uintptr_t table = 0;      // member-native handler table (array of kHandlerTableEntries slots)
    uintptr_t counter = 0;    // registration counter (u32) that the native member function constructor increments
    uintptr_t dispatcher = 0; // rtti::Function::InternalCallNative
    DispatchScan scan;        // what the scan of the first kDispatcherScanBytes of the dispatcher found
    bool tableOk = false;
    // Reader
    uintptr_t reader = 0;     // hook target
    uintptr_t readerCall = 0; // the call instruction of the single caller (checked, never changed)
    uintptr_t handler = 0;    // the GetActionValue handler: the slot proof has to find exactly this one
    bool readerOk = false;
    // Anim variables
    uintptr_t keyX = 0;       // globals that hold the CName hashes of LocomotionInputDirectionX / Y
    uintptr_t keyY = 0;
    uintptr_t animSet = 0;    // the game's setter function (2.50); 0 when it is inlined
    uintptr_t animVtable = 0; // vtable of the anim variable entries (inlined setter, 2.51)
    bool animSetInline = false;
    bool animOk = false;      // only with readerOk
    // Record mirror
    uintptr_t recordLookup = 0; // per-player record lookup (record = lookup(system, handle))
    uintptr_t mirrorLeaf = 0;   // hook target (2.50); 0 when the leaf is inlined in the reader
    bool mirrorInline = false;
    bool mirrorOk = false;
    // first difference per part (empty when the part passed)
    std::string tableWhy, readerWhy, animWhy, mirrorWhy;
};

namespace detail
{
// gamebuild::Match compares at most 128 bytes at a time.
inline bool MatchLong(const Env& aEnv, uintptr_t aAddr, const Bytes& aBytes, std::string* aFound)
{
    constexpr uint16_t kChunk = 96;
    for (uint16_t at = 0; at < aBytes.size; at = static_cast<uint16_t>(at + kChunk))
    {
        const uint16_t n = static_cast<uint16_t>(aBytes.size - at < kChunk ? aBytes.size - at : kChunk);
        const Bytes part{aBytes.data + at, aBytes.mask ? aBytes.mask + at : nullptr, n};
        std::string found;
        if (!gamebuild::Match(aEnv, aAddr + at, part, &found))
        {
            if (aFound)
                *aFound = at == 0 ? found : "+" + std::to_string(at) + ": " + found;
            return false;
        }
    }
    return true;
}

inline bool CheckRel(const Env& aEnv, Selected aSel, uintptr_t aPiece, const Rel& aRel, std::string& aWhy)
{
    const uintptr_t field = aPiece + aRel.off;
    uintptr_t want = 0;
    if (aRel.kind != RelKind::ImageBase)
    {
        want = gamebuild::SiteAddr(aEnv, aSel, aRel.target);
        if (!want)
        {
            aWhy = "the place that the relative field at +" + std::to_string(aRel.off) + " has to point at is not known";
            return false;
        }
    }
    else
    {
        want = reinterpret_cast<uintptr_t>(aEnv.base);
    }
    if (aRel.kind == RelKind::ImageRva)
    {
        uint32_t value = 0;
        if (!gamebuild::Read(aEnv, field, &value, sizeof(value)) || value != gamebuild::Rva(aEnv, want))
        {
            aWhy = "the image-relative field at +" + std::to_string(aRel.off) + " does not hold the expected address";
            return false;
        }
        return true;
    }
    if (gamebuild::RelTarget(aEnv, field) != want)
    {
        aWhy = "the relative field at +" + std::to_string(aRel.off) + " does not point at the expected place";
        return false;
    }
    return true;
}

// True when the layout does not have the piece, or its bytes and relative fields match.
inline bool CheckPiece(const Env& aEnv, Selected aSel, const Piece& aPiece, std::string& aWhy)
{
    const size_t i = gamebuild::Index(aSel.layout);
    if (aPiece.bytes[i].size == 0)
        return true;
    const uintptr_t at = gamebuild::SiteAddr(aEnv, aSel, aPiece.site);
    if (!at)
    {
        aWhy = std::string(aPiece.name) + ": not in the game's address table";
        return false;
    }
    std::string found;
    if (!MatchLong(aEnv, at, aPiece.bytes[i], &found))
    {
        aWhy = std::string(aPiece.name) + ": found [" + found + "]";
        return false;
    }
    std::string why;
    for (uint8_t k = 0; k < aPiece.relCount[i]; ++k)
    {
        if (!CheckRel(aEnv, aSel, at, aPiece.rels[i][k], why))
        {
            aWhy = std::string(aPiece.name) + ": " + why;
            return false;
        }
    }
    return true;
}

inline bool CheckGroup(const Env& aEnv, Selected aSel, Group aGroup, std::string& aWhy)
{
    for (const Piece* p : kPieces)
        if (p->group == aGroup && !CheckPiece(aEnv, aSel, *p, aWhy))
            return false;
    return true;
}
} // namespace detail

// Finds every address of the module under the selection and compares the code. Each part reports separately
// (tableWhy / readerWhy / animWhy / mirrorWhy). True when every part passed; aWhy then is empty, otherwise it holds the first
// difference. A part that did not pass has no usable addresses.
inline bool Check(const Env& aEnv, Selected aSel, Addresses& aOut, std::string& aWhy)
{
    aOut = {};
    aWhy.clear();
    if (!aSel)
    {
        aWhy = "no code layout selected";
        aOut.tableWhy = aOut.readerWhy = aOut.animWhy = aOut.mirrorWhy = aWhy;
        return false;
    }
    const bool l251 = aSel.layout == gamebuild::Layout::L251;

    // Table
    {
        uintptr_t table = gamebuild::AnchorAddr(aEnv, aSel, kDataMemberHandlers);
        uintptr_t counter = gamebuild::AnchorAddr(aEnv, aSel, kDataHandlerCount);
        uintptr_t dispatcher = gamebuild::AnchorAddr(aEnv, aSel, kFnDispatcher);
        std::string why;
        uint8_t code[kDispatcherScanBytes];
        DispatchScan scan;
        if (!table)
            why = "member handler table: not in the game's address table";
        else if (!counter)
            why = "registration counter: not in the game's address table";
        else if (!dispatcher)
            why = "native dispatcher: not in the game's address table";
        if (why.empty())
            detail::CheckGroup(aEnv, aSel, Group::Table, why);
        if (why.empty() && !gamebuild::Read(aEnv, dispatcher, code, sizeof(code)))
            why = "native dispatcher: unreadable";
        if (why.empty())
        {
            scan = ScanDispatcher(code, sizeof(code), gamebuild::Rva(aEnv, dispatcher), gamebuild::Rva(aEnv, table));
            if (scan.tableReads != 1)
                why = "native dispatcher: the member handler table is not read exactly once (reads " + std::to_string(scan.reads) +
                      ", table reads " + std::to_string(scan.tableReads) + ")";
        }
        if (why.empty() && l251)
        {
            const uintptr_t statics = gamebuild::AnchorAddr(aEnv, aSel, kDataStaticHandlers);
            if (!statics || scan.reads != 2 || scan.firstOtherDisp != gamebuild::Rva(aEnv, statics))
                why = "native dispatcher: the static handler table is not the other table that it reads";
        }
        aOut.tableWhy = why;
        aOut.tableOk = why.empty();
        if (aOut.tableOk)
        {
            aOut.table = table;
            aOut.counter = counter;
            aOut.dispatcher = dispatcher;
            aOut.scan = scan;
        }
    }

    // Reader
    {
        const uintptr_t reader = gamebuild::AnchorAddr(aEnv, aSel, kFnReader);
        const uintptr_t handler = gamebuild::AnchorAddr(aEnv, aSel, kFnActionValue);
        const uintptr_t caller = gamebuild::SiteAddr(aEnv, aSel, kPcReaderCaller.site);
        std::string why;
        if (!reader)
            why = "reader: not in the game's address table";
        else if (!handler)
            why = "GetActionValue handler: not in the game's address table";
        else if (!caller)
            why = "reader caller: not in the game's address table";
        else
            detail::CheckGroup(aEnv, aSel, Group::Reader, why);
        aOut.readerWhy = why;
        aOut.readerOk = why.empty();
        if (aOut.readerOk)
        {
            aOut.reader = reader;
            aOut.handler = handler;
            aOut.readerCall = caller + 3; // the call opcode follows the 3-byte mov rcx,this
        }
    }

    // Anim variables
    {
        const uintptr_t keyX = gamebuild::AnchorAddr(aEnv, aSel, kDataAnimKeyX);
        const uintptr_t keyY = gamebuild::AnchorAddr(aEnv, aSel, kDataAnimKeyY);
        const uintptr_t setter = l251 ? 0 : gamebuild::AnchorAddr(aEnv, aSel, kFnAnimSet);
        const uintptr_t vtable = l251 ? gamebuild::AnchorAddr(aEnv, aSel, kDataAnimEntryVtable) : 0;
        std::string why;
        if (!keyX || !keyY)
            why = "anim variable keys: not in the game's address table";
        else if (l251 ? !vtable : !setter)
            why = l251 ? "anim variable entry vtable: not in the game's address table"
                       : "anim variable setter: not in the game's address table";
        else
            detail::CheckGroup(aEnv, aSel, Group::Anim, why);
        aOut.animWhy = why;
        aOut.animOk = why.empty() && aOut.readerOk;
        aOut.animSetInline = l251;
        if (aOut.animOk)
        {
            aOut.keyX = keyX;
            aOut.keyY = keyY;
            aOut.animSet = setter;
            aOut.animVtable = vtable;
        }
    }

    // Record mirror
    {
        const uintptr_t lookup = gamebuild::AnchorAddr(aEnv, aSel, kFnRecordLookup);
        const uintptr_t leaf = l251 ? 0 : gamebuild::AnchorAddr(aEnv, aSel, kFnRecordMirror);
        std::string why;
        if (!lookup)
            why = "record lookup: not in the game's address table";
        else if (!l251 && !leaf)
            why = "record mirror leaf: not in the game's address table";
        else
            detail::CheckGroup(aEnv, aSel, Group::Mirror, why);
        aOut.mirrorWhy = why;
        aOut.mirrorOk = why.empty();
        aOut.mirrorInline = l251;
        if (aOut.mirrorOk)
        {
            aOut.recordLookup = lookup;
            aOut.mirrorLeaf = leaf;
        }
    }

    if (!aOut.tableWhy.empty())
        aWhy = aOut.tableWhy;
    else if (!aOut.readerWhy.empty())
        aWhy = aOut.readerWhy;
    else if (!aOut.animWhy.empty())
        aWhy = aOut.animWhy;
    else if (!aOut.mirrorWhy.empty())
        aWhy = aOut.mirrorWhy;
    return aWhy.empty();
}

struct Verdict
{
    bool ok = false;     // the reader hook may be attached
    bool animOk = false; // the anim variable rewrite is proven as well
    std::string why = "not run";
};

// aHandler = address of the GetActionValue handler found by the slot proof (the anchor); aHashX / aHashY = the CName hashes the
// game resolved for MoveX / MoveY (must equal the constants baked into the lookup sites).
inline Verdict VerifyReader(const Addresses& aSites, uintptr_t aHandler, uint64_t aHashX, uint64_t aHashY)
{
    Verdict v;
    if (!aSites.readerOk)
    {
        v.why = aSites.readerWhy.empty() ? "reader not checked" : aSites.readerWhy;
        return v;
    }
    if (aHandler != aSites.handler)
    {
        v.why = "GetActionValue handler is not at the expected place (different game build)";
        return v;
    }
    if (aHashX != kHashMoveX || aHashY != kHashMoveY)
    {
        v.why = "MoveX / MoveY CName hash differs from the lookup-site constants";
        return v;
    }
    v.ok = true;
    v.why = "reader proven";
    v.animOk = aSites.animOk;
    if (!v.animOk)
        v.why = aSites.animWhy.empty() ? "anim variable rewrite not proven" : aSites.animWhy; // reader hook still allowed (hardware vector overwrite only)
    return v;
}

// Fail-closed proof of the obstacle record mirror (used only after the reader is proven and hooked). A mismatch leaves the
// mirror off; the reader verdict is unaffected.
inline Verdict VerifyRecordMirror(const Addresses& aSites)
{
    Verdict v;
    if (!aSites.mirrorOk)
    {
        v.why = aSites.mirrorWhy.empty() ? "record mirror not checked" : aSites.mirrorWhy;
        return v;
    }
    v.ok = true;
    v.why = "record mirror proven";
    return v;
}

// Vector stored into the obstacle record while Locomotion is active (the caller checks Active). Same decision as
// Core::FilterAxis for the scripts: |v| >= deadzone -> (0, min(|v|, 1)) and true (V faces the move direction, so the move is
// straight ahead in the entity frame); below the deadzone -> the input unchanged and false; non-finite -> (0, 0) and false.
inline bool RecordVector(float aX, float aY, float aDeadzone, float& aOutX, float& aOutY)
{
    if (!std::isfinite(aX) || !std::isfinite(aY))
    {
        aOutX = 0.0f;
        aOutY = 0.0f;
        return false;
    }
    const float mag = std::sqrt(aX * aX + aY * aY);
    if (!(mag >= aDeadzone))
    {
        aOutX = aX;
        aOutY = aY;
        return false;
    }
    aOutX = 0.0f;
    aOutY = mag > 1.0f ? 1.0f : mag;
    return true;
}

// The reader's early-out test on the slot-0 result: ref block present, strong count non-zero, object present. aCount is the
// strong count read from the ref block (the caller reads memory; this keeps the rule testable offline).
constexpr bool ReaderWouldRun(bool aHasRefBlock, int32_t aStrongCount, bool aHasObject)
{
    return aHasRefBlock && aStrongCount != 0 && aHasObject;
}

// ---- arming ----
// Armed only on the game thread by the approach step (every Running step refreshes it), dropped by every other result,
// cancel and begin. Read in the detour: one relaxed atomic load.
class Arming
{
public:
    // False (and disarmed) on a non-finite time or a non-positive TTL.
    bool Arm(double aNow, double aTtlSec)
    {
        if (!std::isfinite(aNow) || !std::isfinite(aTtlSec) || !(aTtlSec > 0.0))
        {
            Disarm();
            return false;
        }
        m_until.store(aNow + (aTtlSec > kMaxArmTtlSec ? kMaxArmTtlSec : aTtlSec), std::memory_order_relaxed);
        return true;
    }
    void Disarm() { m_until.store(0.0, std::memory_order_relaxed); }
    bool Armed(double aNow) const
    {
        const double until = m_until.load(std::memory_order_relaxed);
        return until > 0.0 && aNow < until;
    }

private:
    std::atomic<double> m_until{0.0};
};

// Instance filter. One call site does not mean one object: the reader may run once per locomotion component. The first
// applying call of an arm session latches its instance; every later call of another instance is refused. Release() ends the
// session (called on every unarmed reader call). Track() counts the distinct instances seen on armed calls (cumulative, capped
// at kMaxTracked) so one armed run shows whether the reader is multi-instance. Safe from any thread (atomics only).
class InstanceLatch
{
public:
    static constexpr size_t kMaxTracked = 16;

    void Track(const void* aSelf)
    {
        for (size_t i = 0; i < kMaxTracked; ++i)
        {
            const void* cur = m_seen[i].load(std::memory_order_relaxed);
            if (cur == aSelf)
                return;
            if (!cur)
            {
                const void* expected = nullptr;
                if (m_seen[i].compare_exchange_strong(expected, aSelf, std::memory_order_relaxed) || expected == aSelf)
                    return;
            }
        }
    }
    size_t Distinct() const
    {
        size_t n = 0;
        for (size_t i = 0; i < kMaxTracked; ++i)
            n += m_seen[i].load(std::memory_order_relaxed) ? 1 : 0;
        return n;
    }
    // True when aSelf is (or just became) the latched instance. A refused call is counted.
    bool Admit(const void* aSelf)
    {
        const void* expected = nullptr;
        if (m_latched.compare_exchange_strong(expected, aSelf, std::memory_order_relaxed))
        {
            m_latches.fetch_add(1, std::memory_order_relaxed);
            return true;
        }
        if (expected == aSelf)
            return true;
        m_refused.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    void Release()
    {
        if (m_latched.load(std::memory_order_relaxed))
            m_latched.store(nullptr, std::memory_order_relaxed);
    }
    const void* Latched() const { return m_latched.load(std::memory_order_relaxed); }
    uint64_t Latches() const { return m_latches.load(std::memory_order_relaxed); }
    uint64_t Refused() const { return m_refused.load(std::memory_order_relaxed); }

private:
    std::atomic<const void*> m_latched{nullptr};
    std::atomic<const void*> m_seen[kMaxTracked]{};
    std::atomic<uint64_t> m_latches{0};
    std::atomic<uint64_t> m_refused{0};
};

// Overwrite decision: armed + a live override + no apply fault latched.
constexpr bool ShouldApply(bool aArmed, bool aOverrideLive, bool aFaulted)
{
    return aArmed && aOverrideLive && !aFaulted;
}

// Unit-length clamp of the override vector (the reader's own rule: scale down when |v| > 1, never up). Non-finite -> (0, 0)
// and false.
inline bool ClampUnit(float& aX, float& aY)
{
    if (!std::isfinite(aX) || !std::isfinite(aY))
    {
        aX = 0.0f;
        aY = 0.0f;
        return false;
    }
    const float len2 = aX * aX + aY * aY;
    if (len2 > 1.0f)
    {
        const float inv = 1.0f / std::sqrt(len2);
        aX *= inv;
        aY *= inv;
    }
    return true;
}

// ---- steps on the reader's data where the game has inlined a function the module used to call (no calls into the game other
// than the vtable slots and the lookup that the reader itself uses; the caller guards against faults) ----

// The anim variable setter, inlined in the reader (2.51): the first entry of the container with the key is updated through
// slot kAnimEntrySetSlot of its vtable, exactly as the reader does for an existing entry. The reader's append path is not
// reproduced: after the reader took the snapshot branch both entries exist. An entry whose vtable is not aVtable, a missing
// entry or an implausible count leaves the container alone. True = the value was stored.
inline bool UpdateAnimEntry(uint8_t* aContainer, uint64_t aKey, float aValue, uintptr_t aVtable)
{
    uint32_t count = 0;
    std::memcpy(&count, aContainer + kOffAnimCount, sizeof(count));
    if (count > kAnimMaxEntries)
        return false;
    for (uint32_t i = 0; i < count; ++i)
    {
        uint8_t* entry = aContainer + static_cast<size_t>(i) * kAnimEntrySize;
        uint64_t key = 0;
        std::memcpy(&key, entry + kOffAnimEntryKey, sizeof(key));
        if (key != aKey)
            continue;
        void** vtable = nullptr;
        std::memcpy(&vtable, entry, sizeof(vtable));
        if (reinterpret_cast<uintptr_t>(vtable) != aVtable)
            return false;
        using Set_t = void (*)(void*, float); // (entry [rcx], value [xmm1])
        reinterpret_cast<Set_t>(vtable[kAnimEntrySetSlot])(entry, aValue);
        return true;
    }
    return false;
}

using RecordLookupFn = void* (*)(void*, void*); // (record system, entity handle) -> record or null

// The record of the reader's tail (2.51: the mirror leaf is inlined there): head = sub.vtable[0](sub); the tail is reached only
// when the reader's early-out test passes (aBail otherwise); system = head[+0x28].vtable[+0x1E0](); record = lookup(system,
// head[+0x38]). Null when the reader would have skipped its tail, or there is no record.
inline uint8_t* FindRecord(void* aSelf, RecordLookupFn aLookup, bool& aBail)
{
    aBail = false;
    using Slot_t = uint8_t* (*)(void*);
    using System_t = void* (*)(void*);
    auto* base = static_cast<uint8_t*>(aSelf);
    void* sub = base + kOffSub;
    void** vtable = *static_cast<void***>(sub);
    const uint8_t* head = reinterpret_cast<Slot_t>(vtable[0])(sub);
    const int32_t* refBlock = head ? *reinterpret_cast<const int32_t* const*>(head + kOffHeadRef) : nullptr;
    void* handle = head ? *reinterpret_cast<void* const*>(head + kOffHeadObj) : nullptr;
    if (!ReaderWouldRun(refBlock != nullptr, refBlock ? *refBlock : 0, handle != nullptr))
    {
        aBail = true;
        return nullptr;
    }
    void* owner = *reinterpret_cast<void* const*>(head + kOffHeadSystemOwner);
    if (!owner || !aLookup)
        return nullptr;
    void** ownerVtable = *static_cast<void***>(owner);
    void* system = reinterpret_cast<System_t>(ownerVtable[kVtableOffRecordSystem / sizeof(void*)])(owner);
    return static_cast<uint8_t*>(aLookup(system, handle));
}
} // namespace utpp::freemove::nativein
