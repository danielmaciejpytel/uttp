#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include <bcrypt.h>

#include "BodyHelperRuntime.hpp"
#include "CommonUtil.hpp"
#include "EarlyPoseRuntime.hpp"
#include "State.hpp"
#include "ragdoll/RagdollEpisode.hpp"
#include "mm/BodyFigure.hpp"
#include "mm/BodyDeformerProgramFile.hpp"
#include "mm/BodyHelperBindingFile.hpp"
#include "mm/BodyHelperAdmission.hpp"
#include "mm/BodyHelperBlend.hpp"
#include "mm/BodyHelperCarry.hpp"
#include "mm/BodyHelperCommit.hpp"
#include "mm/BodyDeformerTrace.hpp"
#include "mm/CoreWriteRecord.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string_view>
#include <vector>

namespace utpp::bodyhelperruntime
{
namespace
{
constexpr size_t kMaxBundleFile=2u*1024u*1024u;
enum class Mode:uint32_t { Off,Probe,Apply };
struct Bundle;
// The mesh-length bundle of a body, attached to its rig-length bundle, and the one program with constants in between. Made once at Load and
// shared by every arm. The program is about 750 KB, so it lives here and not per thread; whoever holds `busy` may change and read it.
struct LengthPair
{
    std::shared_ptr<const Bundle> mesh;
    mm::helperblend::Plan plan;
    mm::helperblend::Lengths lengths;
    std::array<uint32_t,mm::helperblend::kLengthBones> nodes{}; // program node of each length bone
    std::unique_ptr<mm::deformoffline::Program> mixed;
    mm::helperblend::Share mixedShare{-1.0f,-1.0f};             // shares `mixed` was made for (-1 = none)
    std::atomic_flag busy=ATOMIC_FLAG_INIT;
};
struct Bundle
{
    std::unique_ptr<mm::deformoffline::Program> program;
    std::array<uint64_t,mm::deformoffline::kMaxNodes> programNames{};
    std::string identity,programFileHash;
    mm::helperbinding::Data binding;
    bool approved=false;               // exact bundle compiled into the DLL (mm/BodyHelperAdmission.hpp)
    int32_t body=mm::helperadmission::kBodyNone;
    mm::helperadmission::Verdict verdict;  // also carries the rig requirement (minimum bones + closure signature) of the approval
    std::vector<uint64_t> bones;       // every bone the plan reads or writes by name (binding CORE, OWNED, CHILD, ANCHOR): the rig signature roots
    const char* label="";              // folder the bundle was loaded from ("man" / "woman" / "woman_mesh")
    std::shared_ptr<LengthPair> lengths; // rig-length bundle only: its mesh-length partner (null = none)
};
// One rig-length bundle per body (skin_helpers\man, skin_helpers\woman), each admitted on its own. A mesh-length bundle is no slot.
constexpr size_t kMaxBundles=2;
struct Slot
{
    std::shared_ptr<const Bundle> bundle;
    mm::bodyhelpercandidate::Plan plan;
    const mm::helperadmission::Layout* layout=nullptr; // rig layout in force (null = the approved base layout)
    std::array<int32_t,mm::helperblend::kLengthBones> lengthBones{}; // merged-rig index of each length bone
    bool lengthsReady=false;                           // bundle->lengths may be used on this rig
    // Entries of the required-helper catalog this body writes, and those of them below a hand (mm/BodyHelperAdmission.hpp ReceiptServes).
    mm::mappingcycle::HelperBits written{},belowHands{};
    bool writtenListed=false;                          // every written helper has its bit
};
struct Active
{
    // A plan for every loaded bundle the armed rig fits. The man and the woman rig have the same closure, so usually both are
    // here and Evaluate picks the one whose body equals the live pose snapshot's body.
    std::array<Slot,kMaxBundles> slots;
    uint32_t slotCount=0;
    bool anyApproved=false;
    uint64_t rig=0;
    uint32_t count=0,requiredCount=0;
    // All-ones availability of the rig, filled once at arm and only read on the hot path (every hook thread shares it).
    std::array<uint8_t,mm::bodyhelpercandidate::kMaxMergedBones> available{};
};

std::atomic<Mode> g_mode{Mode::Off};
std::atomic<bool> g_loaded{false};
std::atomic<Active*> g_active{nullptr};
std::mutex g_coldMutex;
std::vector<std::shared_ptr<const Bundle>> g_bundles;
// Retain every published plan/bundle until DLL shutdown; callbacks only load
// g_active and never participate in reclamation or locking.
std::vector<std::unique_ptr<Active>> g_retained;
std::string g_status="not loaded";
std::atomic<uint64_t> g_evaluated{0},g_rejected{0},g_buildFailed{0},g_proposed{0},g_proposedRecords{0};
std::atomic<uint64_t> g_applied{0},g_appliedRecords{0},g_commitRejected{0},g_jumpRejected{0};
std::array<std::atomic<uint64_t>,size_t(mm::helperadmission::Reject::Count)> g_rejectReason{};
static_assert(kWriterRows==size_t(mm::corewrite::kWriterCount)+1&&kNoWriter==size_t(mm::corewrite::kWriterCount));
static_assert(size_t(Outcome::Body)==size_t(mm::helperadmission::Reject::Body)&&size_t(Outcome::Ragdoll)==size_t(mm::helperadmission::Reject::Ragdoll));
std::atomic<uint64_t> g_covCalls{0};
std::array<std::array<std::atomic<uint64_t>,size_t(Outcome::Count)>,kWriterRows> g_cov{};
// One player FK call: its outcome under every writer of its core write record (or under kNoWriter).
void Tally(uint32_t record,Outcome outcome) noexcept
{
    g_covCalls.fetch_add(1,std::memory_order_relaxed);
    uint32_t writers=record&mm::corewrite::kWriterMask;
    if(!writers){g_cov[kNoWriter][size_t(outcome)].fetch_add(1,std::memory_order_relaxed);return;}
    for(uint32_t w=0;writers;++w,writers>>=1)
        if(writers&1u)g_cov[w][size_t(outcome)].fetch_add(1,std::memory_order_relaxed);
}
// The previous player FK call committed the helpers for a published pose or for a call with the mark of the body's own lengths: its slot
// and time (QueryMeshLengths, QueryDrawnLengths). Cleared by every other outcome.
std::atomic<const Slot*> g_committedSlot{nullptr};
std::atomic<int64_t> g_committedAt{0};
void NoteCommitted(const Slot* slot,int64_t now) noexcept
{
    g_committedAt.store(now,std::memory_order_relaxed);g_committedSlot.store(slot,std::memory_order_release);
}
// What the last player FK call left on screen: the engine's helpers (Measured: with their distance from the graph in g_carry.offset), ours,
// or nothing (first person).
enum class Shown : uint32_t { Engine, Measured, Ours, Nothing };
std::atomic<Shown> g_shown{Shown::Engine};
std::atomic<const Active*> g_shownArm{nullptr}; // the arm and the time of that call
std::atomic<int64_t> g_shownAt{0};
void Show(Shown shown,const Active* arm,int64_t now) noexcept
{
    g_shownArm.store(arm,std::memory_order_relaxed);g_shownAt.store(now,std::memory_order_relaxed);g_shown.store(shown,std::memory_order_relaxed);
}
constexpr double kHoldSeconds=0.1;
// The same for a call of this arm. Nobody sees the calls between two arms, and they show the engine's helpers: what an earlier arm has left
// counts for a moment only.
Shown ShownBefore(const Active* arm,int64_t now) noexcept
{
    const bool counts=g_shownArm.load(std::memory_order_relaxed)==arm||
        mm::TicksFresh(now,g_shownAt.load(std::memory_order_relaxed),static_cast<int64_t>(kHoldSeconds*double(util::QpcFrequency())));
    return counts?g_shown.load(std::memory_order_relaxed):Shown::Engine;
}
void StoreMeshReady(bool ready) noexcept { mm::bodyfigure::g_meshReady.store(ready,std::memory_order_release); }
thread_local mm::bodyhelpercandidate::Scratch g_scratch;
thread_local mm::helperpatch::Patch g_patch;
// Receipt of the last recorded recompute of this thread, for the row after the body shape stage (NoteAfterShape).
struct Recorded { uint64_t desc=0,generation=0,cycle=0;int64_t started=0,last=0,now=0; };
thread_local Recorded g_recorded;

// Weight-0 writer recompute (mm/BodyHelperAdmission.hpp Route, mm/BodyHelperCarry.hpp). One state for the player: its FK calls run one
// after another (on changing worker threads), so a try-lock is enough; a call that finds it busy writes nothing on a weight-0 writer's
// frame and does not update it on a reference frame.
std::atomic<bool> g_zeroOn{true};
struct Carry
{
    const Active* active=nullptr;const Slot* slot=nullptr;uint32_t count=0;
    int64_t updated=0;          // last call that set `offset` (any route)
    int64_t lastWritten=0;      // last weight-0 writer's commit (start of the fade back)
    bool valid=false,offsetIdentity=true,carriedIdentity=true;
    // Calls with the mark of the body's own lengths: `offset` is on its way to the graph, or to the engine's values while a receipt does
    // not serve the body, and arrives after fadeLeft seconds. Every other write starts a new way.
    bool towardEngine=false;
    float fadeLeft=mm::helpercarry::kFadeSeconds;
    int64_t served=0; // ticks of the last such call whose receipt served the body
    mm::helpercarry::Offsets offset{},carried{},live{};
    void Restart(bool engine) noexcept { towardEngine=engine;fadeLeft=mm::helpercarry::kFadeSeconds; }
};
Carry g_carry;
std::atomic_flag g_carryBusy=ATOMIC_FLAG_INIT;
struct CarryLock
{
    bool held;
    explicit CarryLock(bool take=true) noexcept:held(take&&!g_carryBusy.test_and_set(std::memory_order_acquire)){}
    ~CarryLock(){if(held)g_carryBusy.clear(std::memory_order_release);}
    CarryLock(const CarryLock&)=delete;CarryLock& operator=(const CarryLock&)=delete;
};
// A published-pose commit shows the graph: the offset the next weight-0 run carries is the identity.
void CarryNoteGraphShown(const Active* active,const Slot* slot,uint32_t count,int64_t now) noexcept
{
    CarryLock lock;if(!lock.held)return;
    g_carry.active=active;g_carry.slot=slot;g_carry.count=count;g_carry.updated=now;g_carry.lastWritten=0;
    g_carry.valid=true;g_carry.offsetIdentity=true;g_carry.carriedIdentity=true;g_carry.Restart(false);
}
// One call with the mark of the body's own lengths. The helpers always show the graph of those lengths, as they do in the poses of the
// mod: the engine's own values are for the rig's lengths, so their distance from the graph is no reference worth keeping. It is only the
// place to come from: `kept` = the last call showed the graph with g_carry.offset, else it showed the engine's helpers or nothing.
// serve = false: the receipt does not serve the body. For kHoldSeconds nothing changes (the length stage keeps its lengths as long); then
// the helpers are led to the engine's values, and Arrived = they stay with them.
enum class OwnStep : uint32_t { Write, Arrived, Failed };
OwnStep StepOwnLengths(bool kept,Shown shown,bool serve,int64_t now) noexcept
{
    namespace hc=mm::helpercarry;
    const double hz=double(util::QpcFrequency());
    float seconds=0.0f;
    if(kept)seconds=static_cast<float>(double(now-g_carry.updated)/hz);
    else
    {
        g_carry.offsetIdentity=shown==Shown::Nothing||shown==Shown::Ours; // ours of another arm or too long ago: the graph at once
        g_carry.Restart(!serve);
        if(!g_carry.offsetIdentity&&!hc::Measure(g_patch,g_carry.offset))return OwnStep::Failed;
    }
    if(serve)g_carry.served=now;
    else if(shown==Shown::Ours&&double(now-g_carry.served)<kHoldSeconds*hz)
        return hc::Apply(g_patch,g_carry.offset,g_carry.offsetIdentity)?OwnStep::Write:OwnStep::Failed;
    if(g_carry.towardEngine==serve)g_carry.Restart(!serve);
    const float alpha=seconds<g_carry.fadeLeft?seconds/g_carry.fadeLeft:1.0f;
    g_carry.fadeLeft-=seconds;
    if(!serve)
    {
        if(!(alpha<1.0f))return OwnStep::Arrived;
        if(!hc::Measure(g_patch,g_carry.live)||!hc::Blend(g_carry.offset,g_carry.offsetIdentity,g_carry.live,g_patch.count,alpha,g_carry.offset))
            return OwnStep::Failed;
        g_carry.offsetIdentity=false;
    }
    else if(!g_carry.offsetIdentity)
    {
        g_carry.live.fill({});
        if(!(alpha<1.0f))g_carry.offsetIdentity=true;
        else if(!hc::Blend(g_carry.offset,false,g_carry.live,g_patch.count,alpha,g_carry.offset))return OwnStep::Failed;
    }
    return hc::Apply(g_patch,g_carry.offset,g_carry.offsetIdentity)?OwnStep::Write:OwnStep::Failed;
}

// Shares of the mesh lengths in the records of this call (0 without a mesh-length bundle).
mm::helperblend::Share MeshShare(const Slot& slot,std::span<const float> records) noexcept
{
    namespace hb=mm::helperblend;namespace bf=mm::bodyfigure;
    if(!slot.lengthsReady)return {};
    hb::TrunkStage stage;bf::Shares shares;
    if(bf::g_active.load(std::memory_order_acquire)&&bf::g_shares.Read(shares)&&shares.body==slot.bundle->body)
        stage={shares.trunk,hb::ClavicleSlider(shares.shoulderCm)};
    return hb::ShareFromRecords(slot.bundle->lengths->lengths,slot.lengthBones,records,mm::helperpatch::kRecordFloats,stage);
}
// The helper program for one call. With both shares 0 or both 1 the loaded programs themselves; else the pair's mixed program, made again
// only when a share changed and held until this object is gone (Build reads it). When another call holds it, the loaded program that is
// nearer for the arms is used.
struct ProgramChoice
{
    const mm::deformoffline::Program* program;
    LengthPair* held=nullptr;
    ProgramChoice(const Slot& slot,const mm::helperblend::Share& share) noexcept:program(slot.bundle->program.get())
    {
        if(!(share.arms>0.0f||share.trunk>0.0f))return;
        LengthPair& pair=*slot.bundle->lengths;
        const auto& mesh=*pair.mesh->program;
        if((share.arms<1.0f||share.trunk<1.0f)&&!pair.busy.test_and_set(std::memory_order_acquire))
        {
            held=&pair;
            if(pair.mixedShare!=share)
                pair.mixedShare=mm::helperblend::Blend(pair.plan,*slot.bundle->program,mesh,share,*pair.mixed)?share:mm::helperblend::Share{-1.0f,-1.0f};
            if(pair.mixedShare==share){program=pair.mixed.get();return;}
        }
        if(share.arms>=0.5f)program=&mesh;
    }
    ~ProgramChoice(){if(held)held->busy.clear(std::memory_order_release);}
    ProgramChoice(const ProgramChoice&)=delete;ProgramChoice& operator=(const ProgramChoice&)=delete;
};

bool ReadBounded(const std::filesystem::path& path,std::vector<uint8_t>& bytes)
{
    std::ifstream file(path,std::ios::binary);
    if(!file)return false;
    file.seekg(0,std::ios::end);const auto end=static_cast<std::streamoff>(file.tellg());
    if(end<=0||static_cast<uint64_t>(end)>kMaxBundleFile)return false;
    file.seekg(0,std::ios::beg);
    std::vector<uint8_t> next(static_cast<size_t>(end));
    file.read(reinterpret_cast<char*>(next.data()),static_cast<std::streamsize>(next.size()));
    if(!file||static_cast<size_t>(file.gcount())!=next.size())return false;
    bytes=std::move(next);return true;
}

using util::Sha256Hex;

bool ParseMode(const std::vector<uint8_t>& bytes,Mode& mode)
{
    const std::string text(bytes.begin(),bytes.end());std::istringstream input(text);
    std::string token,extra;if(!(input>>token)||(input>>extra))return false;
    if(token=="OFF")mode=Mode::Off;
    else if(token=="PROBE")mode=Mode::Probe;
    else if(token=="APPLY")mode=Mode::Apply;
    else return false;
    return true;
}

void SetStatus(std::string value)
{
    std::lock_guard<std::mutex> lock(g_coldMutex);g_status=std::move(value);
}
bool Contains(std::span<const uint64_t> values,uint64_t value)
{ return std::find(values.begin(),values.end(),value)!=values.end(); }
} // namespace

bool Enabled() noexcept
{
    return g_loaded.load(std::memory_order_acquire)&&g_mode.load(std::memory_order_acquire)!=Mode::Off;
}

bool ApplyEnabled() noexcept
{
    return g_loaded.load(std::memory_order_acquire)&&g_mode.load(std::memory_order_acquire)==Mode::Apply;
}

namespace
{
struct BodyFolder { const wchar_t* dir; const char* label; int32_t body; mm::helperadmission::Variant variant=mm::helperadmission::Variant::RigLengths; };
constexpr std::array<BodyFolder,kMaxBundles> kBodyFolders{{
    {L"man","man",mm::helperadmission::kBodyMan},{L"woman","woman",mm::helperadmission::kBodyWoman}}};
constexpr BodyFolder kMeshFolder{L"woman_mesh","woman_mesh",mm::helperadmission::kBodyWoman,mm::helperadmission::Variant::MeshLengths};

// One bundle folder. Returns null with `why` set when the folder has no usable bundle for this mode. The folder decides nothing by
// itself: APPLY needs the exact approved bytes (mm/BodyHelperAdmission.hpp: SHA-256 of both files + declared counts), the
// structural/hash checks below prove identity, not anatomical validity, and an approved bundle must sit in the folder of its body.
std::shared_ptr<Bundle> LoadBundleFolder(const std::filesystem::path& folder,Mode mode,const BodyFolder& which,std::string& why)
{
    std::vector<uint8_t> programBytes,bindingBytes;
    std::error_code ec;
    if(!std::filesystem::exists(folder,ec)){why="no folder";return nullptr;}
    if(!ReadBounded(folder/L"program.ir",programBytes)||!ReadBounded(folder/L"binding.dat",bindingBytes))
    { why="program.ir or binding.dat missing or exceeds 2 MiB";return nullptr; }
    auto next=std::make_shared<Bundle>();next->program=std::make_unique<mm::deformoffline::Program>();next->label=which.label;
    next->programFileHash=Sha256Hex(programBytes);
    if(next->programFileHash.empty()){why="CNG SHA-256 failed";return nullptr;}
    const std::string programText(programBytes.begin(),programBytes.end());
    std::istringstream programInput(programText);
    if(!mm::deformerfile::Read(programInput,*next->program,next->programNames,next->identity))
    { why="program.ir parser rejected bundle";return nullptr; }
    const std::string bindingText(bindingBytes.begin(),bindingBytes.end());
    std::istringstream bindingInput(bindingText);
    if(!mm::helperbinding::Read(bindingInput,*next->program,
        {next->programNames.data(),next->program->nodeCount},next->identity,next->programFileHash,next->binding))
    { why="binding.dat parser or byte-hash identity rejected bundle";return nullptr; }
    const auto verdict=mm::helperadmission::Admit(static_cast<mm::helperadmission::Mode>(mode),next->programFileHash,Sha256Hex(bindingBytes),
        static_cast<uint32_t>(next->binding.owned.size()),static_cast<uint32_t>(next->binding.children.size()));
    if(verdict.decision==mm::helperadmission::Decision::RefuseApply)
    { why="APPLY blocked: bundle is not an approved helper bundle for runtime writes; use OFF or PROBE";return nullptr; }
    if(verdict.approved&&verdict.body!=which.body)
    { why="bundle is approved for the other body, wrong folder";return nullptr; }
    if(verdict.approved&&verdict.variant!=which.variant)
    { why="bundle is approved for other bone lengths, wrong folder";return nullptr; }
    if(!verdict.approved&&which.variant!=mm::helperadmission::Variant::RigLengths)
    { why="bundle for the mesh bone lengths is not approved";return nullptr; }
    next->approved=verdict.approved;next->body=verdict.body;next->verdict=verdict;
    const auto& b=next->binding;
    next->bones=b.physicalCore;
    for(const auto* group:{&b.programCore,&b.owned,&b.children})next->bones.insert(next->bones.end(),group->begin(),group->end());
    next->bones.push_back(b.anchor);
    return next;
}

bool SameBinding(const mm::helperbinding::Data& a,const mm::helperbinding::Data& b)
{
    return a.anchor==b.anchor&&a.anchorNode==b.anchorNode&&a.physicalCore==b.physicalCore&&a.owned==b.owned&&a.children==b.children&&
        a.programCore==b.programCore&&
        std::equal(a.locals.begin(),a.locals.end(),b.locals.begin(),b.locals.end(),[](const auto& x,const auto& y)
            {return x.nameHash==y.nameHash&&x.replaceTranslation==y.replaceTranslation&&x.translation.x==y.translation.x&&
                    x.translation.y==y.translation.y&&x.translation.z==y.translation.z;})&&
        std::equal(a.outputs.begin(),a.outputs.end(),b.outputs.begin(),b.outputs.end(),[](const auto& x,const auto& y)
            {return x.nameHash==y.nameHash&&x.programIndex==y.programIndex;});
}

// Joins the mesh-length bundle to the rig-length bundle of the same body. One plan serves both programs, so they must read and write the
// same bones through the same nodes. Null with `why` set when they do not.
std::shared_ptr<LengthPair> MakePair(const Bundle& rig,std::shared_ptr<const Bundle> mesh,std::string& why)
{
    if(!rig.approved||rig.body!=mesh->body){why="the rig-length bundle is not the approved one of this body";return nullptr;}
    if(rig.programNames!=mesh->programNames||!SameBinding(rig.binding,mesh->binding))
    { why="bones differ from the rig-length bundle";return nullptr; }
    auto pair=std::make_shared<LengthPair>();
    pair->plan=mm::helperblend::MakePlan(*rig.program,*mesh->program,static_cast<int32_t>(rig.binding.anchorNode));
    if(!pair->plan.valid){why="wiring differs from the rig-length bundle";return nullptr;}
    pair->lengths=mm::helperblend::ReadLengths(*rig.program,*mesh->program,{rig.programNames.data(),rig.program->nodeCount},
        [](std::string_view name){return mm::integ::CNameHash(name);},pair->nodes);
    if(!pair->lengths.valid){why="clavicle, forearm and hand lengths do not tell the two bundles apart";return nullptr;}
    pair->mixed=std::make_unique<mm::deformoffline::Program>(*rig.program);
    pair->mesh=std::move(mesh);
    return pair;
}
} // namespace

bool Load(const std::wstring& directoryDll)
{
    std::lock_guard<std::mutex> lock(g_coldMutex);
    if(directoryDll.empty()||g_hot.armed.load(std::memory_order_acquire))
    { g_status="load requires a nonempty DLL directory while disarmed";return false; }
    g_active.store(nullptr,std::memory_order_release);StoreMeshReady(false);
    g_mode.store(Mode::Off,std::memory_order_release);
    g_loaded.store(false,std::memory_order_release);
    g_bundles.clear();
    try
    {
        const auto root=std::filesystem::path(directoryDll)/L"skin_helpers";
        std::vector<uint8_t> modeBytes;
        if(!ReadBounded(root/L"mode.txt",modeBytes))
        { g_status="skin_helpers/mode.txt missing or exceeds 2 MiB";return false; }
        Mode mode=Mode::Off;
        if(!ParseMode(modeBytes,mode)){g_status="invalid skin helpers mode";return false;}
        if(mode==Mode::Off)
        { g_loaded.store(true,std::memory_order_release);g_status="OFF";return true; }
        // skin_helpers/man and skin_helpers/woman are admitted independently: a missing, broken or unapproved bundle
        // of one body never disables the other. mode.txt only selects the mode and can never promote an unapproved bundle.
        std::vector<std::shared_ptr<const Bundle>> loaded;
        std::string loadedText,skippedText,meshText;
        for(const auto& which:kBodyFolders)
        {
            std::string why;
            auto bundle=LoadBundleFolder(root/which.dir,mode,which,why);
            if(bundle&&which.body==kMeshFolder.body)
            {
                std::string meshWhy;
                if(auto mesh=LoadBundleFolder(root/kMeshFolder.dir,mode,kMeshFolder,meshWhy))
                    bundle->lengths=MakePair(*bundle,std::move(mesh),meshWhy);
                meshText=std::string("; mesh bone lengths of ")+which.label+(bundle->lengths?": loaded":": not available - "+meshWhy);
            }
            if(bundle)
            {
                loadedText+=std::string(loadedText.empty()?"":", ")+which.label+(bundle->approved?" (body "+std::to_string(bundle->body)+")":" (not approved)");
                loaded.push_back(std::move(bundle));
            }
            else skippedText+=std::string(skippedText.empty()?"":"; ")+which.label+": "+why;
        }
        if(loaded.empty()){g_status="no usable helper bundle ("+skippedText+")";return false;}
        g_bundles=std::move(loaded);g_mode.store(mode,std::memory_order_release);
        g_loaded.store(true,std::memory_order_release);
        g_status=(mode==Mode::Apply?"APPLY approved helper bundles loaded: "+loadedText:"PROBE bundles loaded: "+loadedText+"; writes disabled")+
                 (skippedText.empty()?"":"; skipped - "+skippedText)+meshText;
        return true;
    }
    catch(...)
    { g_bundles.clear();g_status="bundle load allocation or filesystem failure";return false; }
}

bool PrepareArm(uint64_t rig,std::span<const int16_t> parents,
                std::span<const uint64_t> names,std::span<const uint64_t> requiredHelpers)
{
    g_active.store(nullptr,std::memory_order_release);StoreMeshReady(false);
    if(g_hot.armed.load(std::memory_order_acquire)||!Enabled()||!rig||parents.empty()||
       parents.size()!=names.size()||parents.size()>mm::bodyhelpercandidate::kMaxMergedBones||
       requiredHelpers.empty()||requiredHelpers.size()>mm::mappingcycle::kMaxBones)
        return false;
    try
    {
        std::lock_guard<std::mutex> lock(g_coldMutex);
        if(g_hot.armed.load(std::memory_order_acquire)||g_bundles.empty()||g_mode.load(std::memory_order_relaxed)==Mode::Off)
            return false;
        // g_coldMutex is held here: set g_status directly (SetStatus would deadlock).
        for(uint32_t i=0;i<requiredHelpers.size();++i)
        {
            if(!requiredHelpers[i]||Contains(requiredHelpers.first(i),requiredHelpers[i]))
            { g_status="mapping-cycle required helper catalog is invalid";return false; }
        }
        std::array<int32_t,mm::bodyhelpercandidate::kMaxMergedBones> converted{};
        for(uint32_t i=0;i<parents.size();++i)converted[i]=parents[i];
        auto active=std::make_unique<Active>();active->rig=rig;
        active->count=static_cast<uint32_t>(parents.size());
        std::fill_n(active->available.begin(),parents.size(),uint8_t(1));
        active->requiredCount=static_cast<uint32_t>(requiredHelpers.size());
        const std::array<uint64_t,3> protectedTranslations{
            mm::integ::CNameHash("Root"),mm::integ::CNameHash("Hips"),mm::integ::CNameHash("Trajectory")};
        const std::array<uint64_t,2> hands{mm::integ::CNameHash("LeftHand"),mm::integ::CNameHash("RightHand")};
        // One plan per loaded bundle that fits the armed rig. A bundle fits when the rig has at least the approved base and the bones
        // the bundle reads and writes have the approved layout (mm/BodyHelperAdmission.hpp CheckRig); other bones (hair, accessories,
        // garment dangles) do not matter. The 294-bone loading rig and a changed game layout publish no plan; the previous plan was
        // already withdrawn above. The man and woman bundles share one layout, so the body is chosen per call from the live pose.
        std::string notes;char text[512];
        for(const auto& bundle:g_bundles)
        {
            const auto skip=[&](const std::string& why){notes+=std::string(notes.empty()?"":"; ")+bundle->label+": "+why;};
            mm::helperadmission::RigSignature sig;
            const mm::helperadmission::Layout* layout=nullptr;
            const auto check=mm::helperadmission::CheckRig<int16_t>(bundle->verdict,names,parents,bundle->bones,&sig,&layout);
            if(check==mm::helperadmission::RigCheck::TooFewBones)
            {
                std::snprintf(text,sizeof text,"arm refused: rig of %u bones is smaller than the merged player rig the approved helper bundle is valid for (at least %u bones)",
                    static_cast<uint32_t>(parents.size()),bundle->verdict.baseMinBones);
                skip(text);continue;
            }
            if(check==mm::helperadmission::RigCheck::SignatureMismatch)
            {
                std::string others;
                for(const auto& l:mm::helperadmission::kRigLayouts)
                    if(l.body==bundle->body)
                    {
                        char one[96];std::snprintf(one,sizeof one,", %.*s %u bones %016llx",static_cast<int>(l.label.size()),l.label.data(),l.closureBones,
                            static_cast<unsigned long long>(l.closureFingerprint));
                        others+=one;
                    }
                std::snprintf(text,sizeof text,"arm refused: the bones the approved helper bundle reads and writes (%u bones, fingerprint %016llx, %s) differ from the approved layouts (base %u bones %016llx%s; rig of %u bones)",
                    sig.bones,static_cast<unsigned long long>(sig.fingerprint),sig.ok?"complete":"incomplete or malformed",bundle->verdict.closureBones,
                    static_cast<unsigned long long>(bundle->verdict.closureFingerprint),others.c_str(),static_cast<uint32_t>(parents.size()));
                skip(text);continue;
            }
            Slot& slot=active->slots[active->slotCount];
            const auto& b=bundle->binding;
            // A further layout (arm cyberware): its regrouped helpers are either written relative to the group's parent or left to the
            // engine on this rig (then not owned here). The layout is refused when the rig does not show the regrouping it names.
            std::array<std::pair<uint64_t,uint64_t>,mm::helperadmission::kMaxRegroup> regrouped{};
            std::array<uint64_t,mm::helperadmission::kMaxRegroup> left{},groups{};
            uint32_t regroupedCount=0,leftCount=0,groupCount=0;
            std::vector<uint64_t> owned=b.owned;
            std::vector<mm::bodyhelpercandidate::HelperOutput> outputs=b.outputs;
            if(layout)
            {
                if(!mm::helperadmission::ResolveRegroup<int16_t>(*layout,names,parents,regrouped,regroupedCount,left,leftCount))
                { skip("arm refused: the rig does not hang the helpers of layout "+std::string(layout->label)+" under its groups");continue; }
                for(uint32_t k=0;k<layout->regroupCount;++k)
                    if(!Contains({groups.data(),groupCount},layout->regroup[k].group))groups[groupCount++]=layout->regroup[k].group;
                for(uint32_t k=0;k<leftCount;++k)
                {
                    const auto o=std::find(owned.begin(),owned.end(),left[k]);
                    if(o==owned.end())continue;
                    outputs.erase(outputs.begin()+(o-owned.begin()));owned.erase(o);
                }
            }
            auto result=mm::bodyhelpercandidate::Prepare(*bundle->program,
                {bundle->programNames.data(),bundle->program->nodeCount},
                {converted.data(),parents.size()},names,b.programCore,b.physicalCore,b.locals,
                protectedTranslations,owned,b.children,outputs,b.anchor,slot.plan,{regrouped.data(),regroupedCount},{groups.data(),groupCount});
            if(!result){skip("skin helpers Prepare rejected catalog, code="+std::to_string(uint32_t(result.error))+" index="+std::to_string(result.index));continue;}
            bool catalogOk=true;
            for(uint32_t k=0;k<slot.plan.helperPlan.outputCount;++k)
                if(!Contains(requiredHelpers,names[slot.plan.helperPlan.outputs[k]]))catalogOk=false;
            if(!catalogOk){skip("skin helper output is absent from mapping-cycle required helper catalog");continue;}
            slot.written={};slot.belowHands={};slot.writtenListed=true;
            for(uint32_t k=0;k<slot.plan.helperPlan.outputCount;++k)
            {
                const uint32_t i=slot.plan.helperPlan.outputs[k];
                const auto at=static_cast<size_t>(std::find(requiredHelpers.begin(),requiredHelpers.end(),names[i])-requiredHelpers.begin());
                if(at>=mm::mappingcycle::kListedHelpers){slot.writtenListed=false;break;}
                const uint64_t bit=uint64_t{1}<<(at%64);
                slot.written[at/64]|=bit;
                int32_t above=converted[i];
                for(uint32_t steps=0;above>=0&&steps<active->count;++steps,above=converted[above])
                    if(Contains(hands,names[above])){slot.belowHands[at/64]|=bit;break;}
            }
            // Helpers left to the engine always stand where the rig's lengths put them: such a rig keeps the rig's lengths.
            if(bundle->lengths&&!leftCount)
            {
                slot.lengthsReady=true;
                for(uint32_t k=0;k<mm::helperblend::kLengthBones;++k)
                {
                    const auto at=std::find(names.begin(),names.end(),bundle->programNames[bundle->lengths->nodes[k]]);
                    if(at==names.end()){slot.lengthsReady=false;break;}
                    slot.lengthBones[k]=static_cast<int32_t>(at-names.begin());
                }
            }
            slot.bundle=bundle;slot.layout=layout;++active->slotCount;
            if(bundle->approved)active->anyApproved=true;
        }
        if(!active->slotCount){g_status=notes;return false;}
        std::string armed;
        for(uint32_t i=0;i<active->slotCount;++i)
            armed+=std::string(i?", ":"")+active->slots[i].bundle->label+" (body "+std::to_string(active->slots[i].bundle->body)+", rig layout "+
                (active->slots[i].layout?std::string(active->slots[i].layout->label):std::string("base"))+
                (active->slots[i].lengthsReady?", mesh bone lengths":"")+")";
        auto* published=active.get();g_retained.push_back(std::move(active));
        g_active.store(published,std::memory_order_release);StoreMeshReady(MeshLengthsArmed());
        g_status="arm plan prepared: "+armed+(notes.empty()?"":"; skipped - "+notes);return true;
    }
    catch(...)
    { SetStatus("skin helpers arm preparation allocation failure");return false; }
}

bool Evaluate(uint8_t* desc,uint8_t* bones,uint32_t count,uint64_t rig,
              const mm::mappingcycle::Receipt& receipt,int64_t now) noexcept
{
    g_evaluated.fetch_add(1,std::memory_order_relaxed);
    const uint32_t record=mm::corewrite::Current(); // which layers wrote core bones in this FK call
    mm::corewrite::MarkEvaluated();
    namespace ha=mm::helperadmission;
    const bool ownLengths=ha::OwnLengths(record);
    // Only a commit for a published pose or with the mark sets this again. A call for another rig says nothing about the player's helpers;
    // the player's own call may come from a new descriptor before the next arm, and then nothing is written.
    const Slot* const committedBefore=g_committedSlot.exchange(nullptr,std::memory_order_relaxed);
    Active* active=g_active.load(std::memory_order_acquire);
    const bool otherRig=rig!=g_hot.playerRig.load(std::memory_order_relaxed);
    bool visible=true;
    auto reject=[=,&visible](ha::Reject why){
        if(why==ha::Reject::Identity&&otherRig)g_committedSlot.store(committedBefore,std::memory_order_release);
        else Show(visible?Shown::Engine:Shown::Nothing,active,now);
        g_rejected.fetch_add(1,std::memory_order_relaxed);g_rejectReason[size_t(why)].fetch_add(1,std::memory_order_relaxed);
        Tally(record,Outcome(uint32_t(why)));return false;};
    const bool approved=active&&active->anyApproved;
    // The hot gate (mm/BodyHelperAdmission.hpp Gate): ragdoll episode = the engine owns V's pose; session owner Mapping (default) or,
    // for an approved bundle only, FK (off switch / rig fallback); armed + MM active; descriptor/rig/count identity; TPP perspective
    // write window; complete mapping-cycle receipt (every required helper still an unmodified native copy); then the body.
    ha::GateInputs gi;
    gi.ragdollGameOwned=ragdoll::GameOwned();
    const auto owner=earlyruntime::CurrentOwner();
    gi.enabled=Enabled();gi.fault=g_hot.fault.load(std::memory_order_acquire);
    gi.planPresent=active!=nullptr;
    gi.ownerOk=ha::OwnerAllows(owner==earlyruntime::Owner::Mapping,owner==earlyruntime::Owner::FK,approved);
    gi.armed=g_hot.armed.load(std::memory_order_acquire);gi.mmActive=g_hot.mmActive.load(std::memory_order_acquire);
    gi.identityOk=active&&desc&&bones&&reinterpret_cast<uint64_t>(desc)==g_hot.playerDesc.load(std::memory_order_relaxed)&&rig==active->rig&&
        count==active->count&&count==g_hot.playerBones.load(std::memory_order_relaxed)&&rig==g_hot.playerRig.load(std::memory_order_relaxed)&&
        reinterpret_cast<uintptr_t>(bones)%alignof(float)==0;
    const int64_t maxAge=g_hot.perspectiveWriteMaxAge.load(std::memory_order_relaxed);
    gi.perspectiveOk=maxAge>0&&g_hot.perspectiveWrite.Allows(now,maxAge);
    // A weight-0 writer's call or a reference call inside its window (mm/BodyHelperAdmission.hpp Route): no motion-active requirement,
    // and the vehicle camera showing the third-person body passes the perspective gate.
    const auto route=ha::RouteOf(record,g_zeroOn.load(std::memory_order_relaxed));
    const bool zeroRoute=route!=ha::Route::Published;
    if(zeroRoute)ha::ZeroRouteInputs(gi,gi.perspectiveOk,record);
    gi.perspectiveOk=gi.perspectiveOk&&maxAge>0;
    visible=gi.perspectiveOk;
    // A receipt the mounted vehicle camera's write veto marked Denied counts on a zero route with the vehicle third-person flag (ReceiptStatusOk).
    using Status=mm::mappingcycle::ConsumeStatus;
    const bool receiptOfCall=active&&ha::ReceiptStatusOk(receipt.status==Status::Complete||(ownLengths&&receipt.status==Status::Incomplete),
        receipt.status==Status::Denied,route,record)&&receipt.required==active->requiredCount&&receipt.startedTicks>0&&
        receipt.lastTicks>=receipt.startedTicks&&mm::TicksFresh(now,receipt.lastTicks,maxAge);
    const bool receiptComplete=receiptOfCall&&receipt.complete&&receipt.covered==active->requiredCount&&receipt.equal==active->requiredCount;
    gi.receiptComplete=receiptComplete||ownLengths; // with the mark the receipt is judged for the body, below
    if(const auto why=ha::Gate(gi);why!=ha::Reject::None)return reject(why);
    mm::integ::PoseSnapshot body;
    if(ownLengths&&zeroRoute)body.bodyType=mm::integ::KnownBody(); // the game's own pose, or one the mod holds at weight 0
    else
    {
        const bool bodyRead=g_mmPose.Read(body);
        if(!ha::SnapshotUsable(route,bodyRead,bodyRead&&body.rig==rig,bodyRead?body.weight:0.0f,
            bodyRead&&mm::TicksFresh(now,body.publishTicks,maxAge)))return reject(ha::Reject::Body);
    }
    // The bundle of the live body: the man and the woman bundle fit the same rig, so the pose snapshot decides which plan may run.
    // A body without a loaded bundle (missing / unapproved / refused at arm) writes nothing; the other body is not affected.
    Slot* slot=nullptr;
    for(uint32_t i=0;i<active->slotCount;++i)
        if(ha::BodyMatches(active->slots[i].bundle->approved,active->slots[i].bundle->body,body.bodyType)){slot=&active->slots[i];break;}
    if(!slot)return reject(ha::Reject::Body);
    if(!ha::OwnerAllows(owner==earlyruntime::Owner::Mapping,owner==earlyruntime::Owner::FK,slot->bundle->approved))return reject(ha::Reject::Gate);
    const bool served=receiptComplete||(receiptOfCall&&slot->writtenListed&&ha::ReceiptServes(receipt,slot->written,slot->belowHands));
    const std::span<const float> records(reinterpret_cast<const float*>(bones),
        size_t(count)*mm::helperpatch::kRecordFloats);
    // With the mark the constants follow the bone lengths of the records; at the rig's lengths this is the bundle's own program. Without it
    // they are the rig's: the game's outside-view vehicle clips and its vault slide have the mesh's lengths too, and the engine's helpers
    // there are for the rig's.
    const ProgramChoice choice(*slot,ownLengths?MeshShare(*slot,records):mm::helperblend::Share{});
    const auto result=mm::bodyhelpercandidate::Build(slot->plan,*choice.program,records,
        {active->available.data(),count},g_scratch,g_patch);
    const auto failed=[=]{Show(Shown::Engine,active,now);
        g_buildFailed.fetch_add(1,std::memory_order_relaxed);Tally(record,Outcome::Build);return false;};
    if(!result)return failed();
    g_proposed.fetch_add(1,std::memory_order_relaxed);
    g_proposedRecords.fetch_add(g_patch.count,std::memory_order_relaxed);
    const bool apply=g_mode.load(std::memory_order_acquire)==Mode::Apply;
    // Weight-0 writer routes (mm/BodyHelperCarry.hpp): the graph records of the patch get the engine's deviation before the commit.
    // Written call: the offset shown on the previous call is carried. Reference call: the engine's live deviation is measured; while it
    // fades back after a written run the call is written with the blend, otherwise the engine's values stay and the live offset is kept.
    // A call with the mark of the body's own lengths, on any route, takes StepOwnLengths instead.
    const bool ownStep=ownLengths&&apply;
    CarryLock carry(zeroRoute||ownStep);
    Outcome zeroOutcome=Outcome::Committed;
    const bool usable=carry.held&&ha::ReferenceUsable(g_carry.valid,g_carry.active==active&&g_carry.slot==slot&&g_carry.count==g_patch.count,
        g_carry.updated,now,maxAge);
    if(ownStep)
    {
        const auto shown=ShownBefore(active,now);
        const auto stay=[&] // with the engine's helpers; the next served call starts where they are now
        {
            const bool measured=carry.held&&mm::helpercarry::Measure(g_patch,g_carry.offset);
            if(measured)
            {
                g_carry.active=active;g_carry.slot=slot;g_carry.count=g_patch.count;g_carry.updated=now;g_carry.lastWritten=0;
                g_carry.valid=true;g_carry.offsetIdentity=false;g_carry.Restart(false);
            }
            reject(ha::Reject::Receipt);
            if(measured)Show(Shown::Measured,active,now);
            return false;
        };
        if(!served&&!(usable&&shown==Shown::Ours))return stay();
        if(carry.held)
        {
            const auto step=StepOwnLengths(usable&&(shown==Shown::Ours||shown==Shown::Measured),shown,served,now);
            if(step==OwnStep::Failed)return failed();
            if(step==OwnStep::Arrived)return stay();
        }
        if(!served)zeroOutcome=Outcome::Fade;
    }
    else if(!served)return reject(ha::Reject::Receipt); // PROBE only: without the mark the gate has asked for a complete receipt
    else if(zeroRoute)
    {
        if(!carry.held){Tally(record,route==ha::Route::ZeroWritten?Outcome::NoReference:Outcome::Reference);return route!=ha::Route::ZeroWritten;}
        if(route==ha::Route::ZeroWritten)
        {
            if(!usable){Show(Shown::Engine,active,now);Tally(record,Outcome::NoReference);return false;}
            if(!mm::helpercarry::Apply(g_patch,g_carry.offset,g_carry.offsetIdentity))return failed();
        }
        else
        {
            if(!mm::helpercarry::Measure(g_patch,g_carry.live))return failed();
            const float alpha=usable&&apply?mm::helpercarry::FadeAlpha(now,g_carry.lastWritten,util::QpcFrequency()):1.0f;
            if(!(alpha<1.0f)||!mm::helpercarry::Blend(g_carry.carried,g_carry.carriedIdentity,g_carry.live,g_patch.count,alpha,g_carry.offset)||
               !mm::helpercarry::Apply(g_patch,g_carry.offset,false))
            {
                std::copy_n(g_carry.live.begin(),g_patch.count,g_carry.offset.begin());
                g_carry.active=active;g_carry.slot=slot;g_carry.count=g_patch.count;g_carry.updated=now;g_carry.lastWritten=0;
                g_carry.valid=true;g_carry.offsetIdentity=false;
                Show(Shown::Engine,active,now);
                Tally(record,Outcome::Reference);
                return true;
            }
            zeroOutcome=Outcome::Fade;
        }
    }
    if(apply)
    {
        struct CommitContext { Active* active;const Slot* slot;uint8_t* desc;uint8_t* bones;uint64_t rig,tag;uint32_t count;int64_t receiptTicks;
                               bool zero,vehicleThirdPerson,ownLengths; };
        CommitContext context{active,slot,desc,bones,rig,*reinterpret_cast<const uint64_t*>(desc+kDescTagOff),count,served?receipt.lastTicks:now,
                              zeroRoute,(record&mm::corewrite::kVehicleThirdPerson)!=0,ownLengths};
        const auto permission=[](void* opaque) noexcept
        {
            const auto& c=*static_cast<const CommitContext*>(opaque);
            LARGE_INTEGER clock{};QueryPerformanceCounter(&clock);
            const auto age=g_hot.perspectiveWriteMaxAge.load(std::memory_order_relaxed);
            const auto liveOwner=earlyruntime::CurrentOwner();
            if(ragdoll::GameOwned()||!Enabled()||g_mode.load(std::memory_order_acquire)!=Mode::Apply||
               g_active.load(std::memory_order_acquire)!=c.active||g_hot.fault.load(std::memory_order_acquire)||
               !g_hot.armed.load(std::memory_order_acquire)||(!c.zero&&!g_hot.mmActive.load(std::memory_order_acquire))||
               !mm::helperadmission::OwnerAllows(liveOwner==earlyruntime::Owner::Mapping,liveOwner==earlyruntime::Owner::FK,c.slot->bundle->approved)||
               reinterpret_cast<uint64_t>(c.desc)!=g_hot.playerDesc.load(std::memory_order_relaxed)||
               c.rig!=g_hot.playerRig.load(std::memory_order_relaxed)||
               c.count!=g_hot.playerBones.load(std::memory_order_relaxed)||
               !(g_hot.perspectiveWrite.Allows(clock.QuadPart,age)||(c.zero&&c.vehicleThirdPerson&&age>0))||
               !mm::TicksFresh(clock.QuadPart,c.receiptTicks,age))return false;
            if(!c.tag||(c.tag!=g_hot.trackA.load(std::memory_order_relaxed)&&c.tag!=g_hot.trackB.load(std::memory_order_relaxed))||
               *reinterpret_cast<uint8_t* const*>(c.desc+kDescBonesOff)!=c.bones||
               *reinterpret_cast<const uint32_t*>(c.desc+kDescCountOff)!=c.count||
               *reinterpret_cast<const uint64_t*>(c.desc+kDescTagOff)!=c.tag)return false;
            if(c.ownLengths&&c.zero)
                return mm::helperadmission::BodyMatches(c.slot->bundle->approved,c.slot->bundle->body,mm::integ::KnownBody());
            mm::integ::PoseSnapshot current;
            return g_mmPose.Read(current)&&mm::helperadmission::BodyMatches(c.slot->bundle->approved,c.slot->bundle->body,current.bodyType)&&current.rig==c.rig&&
                (c.zero||current.weight>0)&&mm::TicksFresh(clock.QuadPart,current.publishTicks,age);
        };
        const auto committed=mm::bodyhelpercommit::Commit(slot->plan.helperPlan,
            {reinterpret_cast<float*>(bones),size_t(count)*mm::helperpatch::kRecordFloats},g_patch,permission,&context);
        if(!committed)
        {
            Show(Shown::Engine,active,now); // the engine's helpers of this call are on screen: the next call with the mark starts there
            g_commitRejected.fetch_add(1,std::memory_order_relaxed);
            if(committed.error==mm::bodyhelpercommit::Error::TranslationJump)g_jumpRejected.fetch_add(1,std::memory_order_relaxed);
            if(zeroRoute&&!ownStep&&route==ha::Route::ZeroReference)
            {
                // the fade frame shows the engine's values: its live deviation is the shown offset, the fade ends
                std::copy_n(g_carry.live.begin(),g_patch.count,g_carry.offset.begin());
                g_carry.updated=now;g_carry.lastWritten=0;g_carry.offsetIdentity=false;
            }
            Tally(record,Outcome::Commit);
            return false;
        }
        g_applied.fetch_add(1,std::memory_order_relaxed);g_appliedRecords.fetch_add(g_patch.count,std::memory_order_relaxed);
        Tally(record,zeroOutcome);
        Show(Shown::Ours,active,now);
        if(ownStep)
        {
            if(served)NoteCommitted(slot,now);
            if(carry.held) // a call without the mark carries, or fades from, what is shown now
            {
                g_carry.active=active;g_carry.slot=slot;g_carry.count=g_patch.count;g_carry.valid=true;
                if(!g_carry.offsetIdentity)std::copy_n(g_carry.offset.begin(),g_patch.count,g_carry.carried.begin());
                g_carry.carriedIdentity=g_carry.offsetIdentity;g_carry.lastWritten=now;g_carry.updated=now;
            }
        }
        else if(!zeroRoute)
        {
            NoteCommitted(slot,now);
            CarryNoteGraphShown(active,slot,g_patch.count,now);
        }
        else if(route==ha::Route::ZeroWritten)
        {
            if(!g_carry.offsetIdentity)std::copy_n(g_carry.offset.begin(),g_patch.count,g_carry.carried.begin());
            g_carry.carriedIdentity=g_carry.offsetIdentity;g_carry.lastWritten=now;g_carry.updated=now;g_carry.Restart(false);
        }
        else { g_carry.offsetIdentity=false;g_carry.updated=now;g_carry.Restart(false); }
        // This is the first point where the local records include the applied
        // helper correction. Keep it separate from FkHook's earlier MM/Aim pair.
        if(mm::bodytrace::g_postHelperCapture.Active())
        {
            mm::bodytrace::g_postHelperCapture.Capture(bones,count,rig,
                reinterpret_cast<uint64_t>(desc),now,GetCurrentThreadId(),receipt.generation,
                receipt.cycle,receipt.startedTicks,receipt.lastTicks);
            g_recorded={reinterpret_cast<uint64_t>(desc),receipt.generation,receipt.cycle,receipt.startedTicks,receipt.lastTicks,now};
        }
    }
    else Tally(record,Outcome::ProposedOnly);
    return true;
}

void NoteAfterShape(const uint8_t* desc,const uint8_t* bones,uint32_t count,uint64_t rig,int64_t now) noexcept
{
    if(!mm::bodytrace::g_postHelperCapture.Active()||g_recorded.now!=now||g_recorded.desc!=reinterpret_cast<uint64_t>(desc))return;
    LARGE_INTEGER clock{};QueryPerformanceCounter(&clock);
    mm::bodytrace::g_postHelperCapture.Capture(bones,count,rig,g_recorded.desc,clock.QuadPart>now?clock.QuadPart:now+1,GetCurrentThreadId(),
        g_recorded.generation,g_recorded.cycle,g_recorded.started,g_recorded.last);
}

MeshLengths QueryMeshLengths(const mm::integ::PoseSnapshot& pose,int64_t now) noexcept
{
    namespace ha=mm::helperadmission;
    if(!ApplyEnabled()||g_hot.fault.load(std::memory_order_acquire))return MeshLengths::Off;
    const Active* active=g_active.load(std::memory_order_acquire);
    if(!active||!g_hot.armed.load(std::memory_order_acquire)||pose.rig!=active->rig)return MeshLengths::NotArmed;
    const Slot* slot=nullptr;
    for(uint32_t i=0;i<active->slotCount&&!slot;++i)if(active->slots[i].lengthsReady)slot=&active->slots[i];
    if(!slot)return MeshLengths::NoBundle;
    if(ragdoll::GameOwned())return MeshLengths::Ragdoll;
    if(!ha::BodyMatches(slot->bundle->approved,slot->bundle->body,pose.bodyType))return MeshLengths::Body;
    const int64_t maxAge=g_hot.perspectiveWriteMaxAge.load(std::memory_order_relaxed);
    if(!g_hot.mmActive.load(std::memory_order_acquire)||!(pose.weight>0.0f)||!mm::TicksFresh(now,pose.publishTicks,maxAge))return MeshLengths::Motion;
    if(!g_hot.perspectiveWrite.Allows(now,maxAge))return MeshLengths::Perspective;
    if(g_committedSlot.load(std::memory_order_acquire)!=slot||!mm::TicksFresh(now,g_committedAt.load(std::memory_order_relaxed),maxAge))
        return MeshLengths::HelpersNotWritten;
    return MeshLengths::Ready;
}

MeshLengths QueryDrawnLengths(uint64_t aRig,int32_t aBody,bool aShownTpp,bool aNeedMesh,int64_t aNow) noexcept
{
    namespace ha=mm::helperadmission;
    if(!ApplyEnabled()||g_hot.fault.load(std::memory_order_acquire))return MeshLengths::Off;
    const Active* active=g_active.load(std::memory_order_acquire);
    if(!active||!g_hot.armed.load(std::memory_order_acquire)||aRig!=active->rig)return MeshLengths::NotArmed;
    const Slot* slot=nullptr;bool any=false;
    for(uint32_t i=0;i<active->slotCount;++i)
    {
        const Slot& s=active->slots[i];
        if(aNeedMesh&&!s.lengthsReady)continue;
        any=true;
        if(!slot&&ha::BodyMatches(s.bundle->approved,s.bundle->body,aBody))slot=&s;
    }
    if(!any)return MeshLengths::NoBundle;
    if(ragdoll::GameOwned())return MeshLengths::Ragdoll;
    if(!slot)return MeshLengths::Body;
    const int64_t maxAge=g_hot.perspectiveWriteMaxAge.load(std::memory_order_relaxed);
    if(!aShownTpp&&!g_hot.perspectiveWrite.Allows(aNow,maxAge))return MeshLengths::Perspective;
    if(g_committedSlot.load(std::memory_order_acquire)!=slot||!mm::TicksFresh(aNow,g_committedAt.load(std::memory_order_relaxed),maxAge))
        return MeshLengths::HelpersNotWritten;
    return MeshLengths::Ready;
}

void OnDisarmed() noexcept { StoreMeshReady(false); }

bool MeshLengthsArmed() noexcept
{
    const Active* active=ApplyEnabled()?g_active.load(std::memory_order_acquire):nullptr;
    if(active)for(uint32_t i=0;i<active->slotCount;++i)if(active->slots[i].lengthsReady)return true;
    return false;
}

void NoteNotEvaluated(uint32_t aRecord) noexcept
{
    g_committedSlot.store(nullptr,std::memory_order_relaxed);
    Show(Shown::Engine,nullptr,0);
    if(Enabled())Tally(aRecord,Outcome::NotEvaluated);
}

void SetZeroWriterRecompute(bool aOn) noexcept
{
    g_zeroOn.store(aOn,std::memory_order_relaxed);
    // a later switch-on starts from no measured offset (the first weight-0 writer's call waits for a reference call)
    CarryLock lock;if(lock.held)g_carry.valid=false;
}

bool ZeroWriterRecompute() noexcept { return g_zeroOn.load(std::memory_order_relaxed); }

Coverage ReadCoverage() noexcept
{
    Coverage out;
    out.calls=g_covCalls.load(std::memory_order_relaxed);
    for(size_t w=0;w<kWriterRows;++w)
        for(size_t o=0;o<size_t(Outcome::Count);++o)out.byWriter[w][o]=g_cov[w][o].load(std::memory_order_relaxed);
    return out;
}

void Disable() noexcept
{
    g_loaded.store(false,std::memory_order_release);
    g_mode.store(Mode::Off,std::memory_order_release);
    g_active.store(nullptr,std::memory_order_release);
    StoreMeshReady(false);
}

Counters ReadCounters() noexcept
{
    return {g_evaluated.load(std::memory_order_relaxed),g_rejected.load(std::memory_order_relaxed),
        g_buildFailed.load(std::memory_order_relaxed),g_proposed.load(std::memory_order_relaxed),
        g_proposedRecords.load(std::memory_order_relaxed),g_applied.load(std::memory_order_relaxed),
        g_appliedRecords.load(std::memory_order_relaxed),g_commitRejected.load(std::memory_order_relaxed),g_jumpRejected.load(std::memory_order_relaxed),
        {g_rejectReason[0].load(std::memory_order_relaxed),g_rejectReason[1].load(std::memory_order_relaxed),
         g_rejectReason[2].load(std::memory_order_relaxed),g_rejectReason[3].load(std::memory_order_relaxed),
         g_rejectReason[4].load(std::memory_order_relaxed),g_rejectReason[5].load(std::memory_order_relaxed),
         g_rejectReason[6].load(std::memory_order_relaxed)}};
}

std::vector<uint64_t> RequiredCatalog()
{
    std::vector<uint64_t> out;
    try
    {
        std::lock_guard<std::mutex> lock(g_coldMutex);
        if(g_mode.load(std::memory_order_relaxed)==Mode::Off)return out;
        // Union over the approved bundles (the man bundle owns the woman bundle's helper bones plus the two right lower-leg helpers and hand helpers,
        // so the union is the man bundle's list).
        for(const auto& bundle:g_bundles)
        {
            if(!bundle->approved)continue;
            for(const auto* group:{&bundle->binding.owned,&bundle->binding.children})
                for(const uint64_t hash:*group)if(!Contains(out,hash))out.push_back(hash);
        }
    }
    catch(...){out.clear();}
    return out;
}

std::string Status()
{
    std::lock_guard<std::mutex> lock(g_coldMutex);return g_status;
}
} // namespace utpp::bodyhelperruntime
