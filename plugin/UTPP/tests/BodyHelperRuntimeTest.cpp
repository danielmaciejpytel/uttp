// End-to-end check of the real BodyHelperRuntime (Load admission, PrepareArm, hot gate, Evaluate + Commit) on the recorded
// man and woman fixtures (Build/test-data/body_helper_man and body_helper_woman, derived from local recordings; not shipped).
// Layout under test: skin_helpers/mode.txt + skin_helpers/man/{program.ir,binding.dat} + skin_helpers/woman/{...}.
// Globals the runtime reads (g_hot, g_mmPose) are defined here, like in EarlyPoseRuntimeTest.
// The woman's bundle for the bone lengths of her mesh (woman_mesh/) comes from a third folder, with its own reference records.
// usage: BodyHelperRuntimeTest <man fixture dir> <woman fixture dir> <woman mesh-length bundle dir>
#include "../src/BodyHelperRuntime.hpp"
#include "../src/EarlyPoseRuntime.hpp"
#include "../src/State.hpp"
#include "../src/mm/BodyFigure.hpp"
#include "../src/mm/BodyHelperAdmission.hpp"
#include "../src/mm/BodyHelperCarry.hpp"
#include "../src/mm/CoreWriteRecord.hpp"
#include "../src/mm/GameIntegration.hpp"
#include "../src/ragdoll/RagdollEpisode.hpp"

#include <Windows.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <initializer_list>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace utpp
{
HotState g_hot;
mm::integ::SeqlockBuffer<mm::integ::PoseSnapshot> g_mmPose;
}
// The performance counter of this program tells the test of each reading: the commit reads it when it asks for its permission, after the helpers
// were computed. The definition of the import slot takes the place of the system's.
static std::function<void()> g_atClock;
static BOOL WINAPI ReadCounter(LARGE_INTEGER* aOut)
{
    static const auto system=reinterpret_cast<BOOL(WINAPI*)(LARGE_INTEGER*)>(GetProcAddress(GetModuleHandleW(L"kernel32.dll"),"QueryPerformanceCounter"));
    if(g_atClock)g_atClock();
    return system(aOut);
}
extern "C" decltype(&ReadCounter) __imp_QueryPerformanceCounter=&ReadCounter;
using namespace utpp;
namespace fs=std::filesystem;
namespace br=utpp::bodyhelperruntime;

namespace
{
constexpr int kBodyWoman=0,kBodyMan=1;
uint32_t g_required=0; // required-helper count of the armed catalog (the union of the loaded bundles' owned helpers)
int g_checks=0,g_failures=0;
void check(bool ok,const std::string& label){++g_checks;if(!ok){++g_failures;std::printf("FAIL %s\n",label.c_str());}}

struct Fixture
{
    std::vector<uint64_t> hashes;std::vector<int16_t> parents;std::vector<float> bones; // stand_armed.s1, 12 floats per rig bone
};
bool LoadFixture(const std::string& dir,Fixture& fx,const std::string& wanted)
{
    std::ifstream in(dir+"/frames.txt");if(!in)return false;
    std::string tag,label;uint32_t rig=0,count=0;int version=0;
    in>>tag>>version>>tag>>rig;
    fx.hashes.resize(rig);fx.parents.resize(rig);fx.bones.assign(size_t(rig)*12,0.f);
    for(uint32_t i=0;i<rig;++i)
    {
        uint32_t idx=0;std::string hash,name;int parent=0;in>>tag>>idx>>hash>>parent>>name;
        fx.hashes[i]=std::strtoull(hash.c_str(),nullptr,16);fx.parents[i]=int16_t(parent);
    }
    bool take=false;
    while(in>>tag)
    {
        if(tag=="FRAME"){in>>label>>count;take=label==wanted;}
        else if(tag=="R"){uint32_t idx=0;in>>idx;float v[12];for(auto& x:v)in>>x;if(take&&idx<rig)std::memcpy(&fx.bones[size_t(idx)*12],v,sizeof v);}
    }
    return true;
}
// Offline reference (expected.txt, independent Python implementation) for one frame label: hash -> t(3) q(4) s(3)
std::map<uint64_t,std::array<double,10>> LoadExpected(const std::string& dir,const std::string& wanted)
{
    std::map<uint64_t,std::array<double,10>> out;std::ifstream in(dir+"/expected.txt");std::string tag,label,hash;
    while(in>>tag>>label>>hash){std::array<double,10> v{};for(auto& x:v)in>>x;if(label==wanted)out[std::strtoull(hash.c_str(),nullptr,16)]=v;}
    return out;
}
double AngleDeg(const float* a,const double* b)
{
    // relative rotation angle of two unit quaternions (x,y,z,w), accurate for tiny angles
    const double rx=-double(a[0])*b[3]+double(a[3])*b[0]-double(a[1])*b[2]+double(a[2])*b[1];
    const double ry=-double(a[1])*b[3]+double(a[3])*b[1]-double(a[2])*b[0]+double(a[0])*b[2];
    const double rz=-double(a[2])*b[3]+double(a[3])*b[2]-double(a[0])*b[1]+double(a[1])*b[0];
    const double rw=double(a[3])*b[3]+double(a[0])*b[0]+double(a[1])*b[1]+double(a[2])*b[2];
    return 2.0*std::atan2(std::sqrt(rx*rx+ry*ry+rz*rz),std::fabs(rw))*180.0/3.14159265358979323846;
}
bool WriteText(const fs::path& p,const std::string& text){std::ofstream o(p,std::ios::binary);o<<text;return bool(o);}
std::string ReadAll(const fs::path& p){std::ifstream i(p,std::ios::binary);std::ostringstream o;o<<i.rdbuf();return o.str();}
bool Has(const std::string& text,const char* part){return text.find(part)!=std::string::npos;}
bool Has(const std::string& text,const std::string& part){return text.find(part)!=std::string::npos;}

int64_t g_hz=0,g_maxAge=0;

// One body: its fixture (recorded merged rig + one recorded frame), its bundle files and the live bone buffer the hook would hand over.
struct Body
{
    const char* label="";const char* folder="";int bodyType=0;
    std::string dir,program,binding;
    Fixture fx;std::vector<float> original;
    uint32_t count=0,owned=0;uint64_t rig=0x1234567890ull;
    uint8_t desc[64]{};uint64_t tag=0xABCDEF01ull;
    std::vector<uint64_t> names;
};
bool Init(Body& b,const char* label,const char* folder,int bodyType,const std::string& dir)
{
    b.label=label;b.folder=folder;b.bodyType=bodyType;b.dir=dir;
    if(!LoadFixture(dir,b.fx,"stand_armed.s1"))return false;
    b.program=ReadAll(fs::path(dir)/"program.ir");b.binding=ReadAll(fs::path(dir)/"binding.dat");
    b.count=uint32_t(b.fx.hashes.size());b.original=b.fx.bones;b.names=b.fx.hashes;
    {std::istringstream in(b.binding);std::string line;while(std::getline(in,line))if(line.rfind("OWNED ",0)==0)++b.owned;}
    return !b.program.empty()&&!b.binding.empty();
}
// Point the descriptor, the hot state and the buffer identity at this body's live buffer (call while disarmed, then arm).
void Bind(Body& b,const float* bones,uint32_t count)
{
    *reinterpret_cast<const float**>(b.desc+kDescBonesOff)=bones;
    *reinterpret_cast<uint32_t*>(b.desc+kDescCountOff)=count;
    *reinterpret_cast<uint64_t*>(b.desc+kDescTagOff)=b.tag;
    g_hot.playerDesc.store(reinterpret_cast<uint64_t>(b.desc));g_hot.playerRig.store(b.rig);g_hot.playerBones.store(count);
    g_hot.trackA.store(b.tag);g_hot.trackB.store(0);g_hot.mmActive.store(true);g_hot.fault.store(false);
    g_hot.perspectiveWriteMaxAge.store(g_maxAge);
}
int64_t Publish(const Body& b,bool tpp,int bodyType,float weight,int64_t offset)
{
    LARGE_INTEGER now{};QueryPerformanceCounter(&now);
    g_hot.perspectiveWrite.Publish(tpp,now.QuadPart);
    mm::integ::PoseSnapshot snap;snap.rig=b.rig;snap.weight=weight;snap.bodyType=bodyType;snap.publishTicks=now.QuadPart+offset;
    g_mmPose.Publish(snap);
    return now.QuadPart;
}
// The same on the test's running clock: the snapshot stamp and the camera stamp are exactly the given ticks (no second clock read
// between the caller's time and the stamp, so a descheduled test thread cannot move the stamp past the call time).
void PublishAt(const Body& b,bool tpp,int bodyType,float weight,int64_t publishTicks,int64_t cameraTicks)
{
    mm::integ::PoseSnapshot snap;snap.rig=b.rig;snap.weight=weight;snap.bodyType=bodyType;snap.publishTicks=publishTicks;
    g_mmPose.Publish(snap);
    g_hot.perspectiveWrite.Publish(tpp,cameraTicks);
}
mm::mappingcycle::Receipt ReceiptAt(int64_t now,bool complete)
{
    mm::mappingcycle::Receipt r;r.status=mm::mappingcycle::ConsumeStatus::Complete;r.complete=complete;
    r.required=r.covered=r.equal=complete?g_required:g_required-1;r.startedTicks=now-20;r.lastTicks=now-10;return r;
}
uint32_t Changed(const Body& b,const std::vector<float>& bones)
{
    uint32_t n=0;for(uint32_t i=0;i<b.count;++i)if(std::memcmp(&bones[size_t(i)*12],&b.original[size_t(i)*12],48)!=0)++n;return n;
}
bool Call(Body& b,std::vector<float>& bones,uint32_t count,const mm::mappingcycle::Receipt& r,int64_t now)
{ return br::Evaluate(b.desc,reinterpret_cast<uint8_t*>(bones.data()),count,b.rig,r,now); }

// Install skin_helpers/mode.txt + the given bundle files for each body folder (null = folder absent).
struct Files{const std::string* program;const std::string* binding;};
void Install(const fs::path& work,const char* mode,Files man,Files woman,Files mesh={nullptr,nullptr})
{
    const fs::path root=work/"skin_helpers";
    std::error_code ec;fs::remove_all(root,ec);fs::create_directories(root);
    WriteText(root/"mode.txt",mode);
    const std::pair<const char*,Files> folders[3]={{"man",man},{"woman",woman},{"woman_mesh",mesh}};
    for(const auto& f:folders)
    {
        if(!f.second.program)continue;
        fs::create_directories(root/f.first);
        WriteText(root/f.first/"program.ir",*f.second.program);WriteText(root/f.first/"binding.dat",*f.second.binding);
    }
}
Files Of(const Body& b){return {&b.program,&b.binding};}
constexpr Files kNone{nullptr,nullptr};
std::string Tampered(const std::string& program)
{
    std::string t=program;const size_t op=t.find("\nOP ");const size_t dot=t.find('.',op);
    t[dot+1]=(t[dot+1]=='7'?'3':'7');return t;
}
std::string TamperedBinding(const std::string& binding)
{
    std::string bad=binding;const size_t hp=bad.find("OWNED ");bad[hp+6]=(bad[hp+6]=='0'?'1':'0');return bad;
}

// What Evaluate wrote equals the offline reference of this body (same tolerances as BodyHelperBundleTest).
void CheckReference(const Body& b,const std::vector<float>& written,const std::string& what)
{
    const auto expected=LoadExpected(b.dir,"stand_armed.s1");
    double mt=0,mq=0,ms=0;uint32_t matched=0;
    for(uint32_t i=0;i<b.count;++i)
    {
        if(std::memcmp(&written[size_t(i)*12],&b.original[size_t(i)*12],48)==0)continue;
        const auto it=expected.find(b.fx.hashes[i]);if(it==expected.end())continue;
        const float* r=&written[size_t(i)*12];const auto& e=it->second;++matched;
        mt=std::fmax(mt,std::sqrt(std::pow(r[0]-e[0],2)+std::pow(r[1]-e[1],2)+std::pow(r[2]-e[2],2)));
        ms=std::fmax(ms,std::sqrt(std::pow(r[8]-e[7],2)+std::pow(r[9]-e[8],2)+std::pow(r[10]-e[9],2)));
        mq=std::fmax(mq,AngleDeg(r+4,e.data()+3));
    }
    std::printf("%s: %u records, max translation %.2e m, rotation %.4f deg, scale %.2e\n",what.c_str(),matched,mt,mq,ms);
    check(matched==b.owned,what+": every written record has a reference value");
    check(mt<2e-5&&mq<0.005&&ms<2e-5,what+": records written by Evaluate equal the offline reference (< 0.002 cm, < 0.005 deg)");
}

// Arm cyberware on the rig: `kids` hang below a group bone under `groupParent` (the group is added when the rig does not have it).
bool Regroup(std::vector<uint64_t>& n,std::vector<int16_t>& p,const char* group,const char* groupParent,std::initializer_list<const char*> kids)
{
    namespace ha=utpp::mm::helperadmission;
    auto find=[&](uint64_t h)->int32_t{for(size_t i=0;i<n.size();++i)if(n[i]==h)return int32_t(i);return -1;};
    int32_t g=find(ha::NameHash(group));
    if(g<0){const int32_t gp=find(ha::NameHash(groupParent));if(gp<0)return false;n.push_back(ha::NameHash(group));p.push_back(int16_t(gp));g=int32_t(n.size()-1);}
    for(const char* k:kids){const int32_t c=find(ha::NameHash(k));if(c<0)return false;p[size_t(c)]=int16_t(g);}
    return true;
}
bool LauncherRig(std::vector<uint64_t>& n,std::vector<int16_t>& p)
{
    return Regroup(n,p,"l_wrist_A_mscl_Offset_GRP","l_Wrist_2_JNT",{"l_wrist_A_mscl_JNT"})&&Regroup(n,p,"l_wrist_B_mscl_Offset_GRP","l_Wrist_2_JNT",{"l_wrist_B_mscl_JNT"})&&
        Regroup(n,p,"l_wrist_C_mscl_Offset_GRP","l_Wrist_2_JNT",{"l_wrist_C_mscl_JNT"})&&
        Regroup(n,p,"launcher_base","l_Wrist_0_JNT",{})&&Regroup(n,p,"up_wrist_left_plate","l_Wrist_2_JNT",{});
}

// Everything one body's bundle must do on its own: admission through Load, the rig guard, the hot gate with its negative controls.
void Suite(Body& S,const Body& O,const fs::path& work)
{
    const std::string L=std::string(S.label)+": ";
    const fs::path bundle=work/"skin_helpers";
    g_hot.armed.store(false);
    std::vector<float>& bones=S.fx.bones;
    auto restore=[&]{bones=S.original;};
    auto call=[&](const mm::mappingcycle::Receipt& r,int64_t now){return Call(S,bones,S.count,r,now);};
    auto changed=[&]{return Changed(S,bones);};
    auto publish=[&](bool tpp,int body,float weight,int64_t offset){return Publish(S,tpp,body,weight,offset);};

    // --- admission through the real Load(): only this body's folder exists
    Install(work,"APPLY\n",S.folder==std::string("man")?Of(S):kNone,S.folder==std::string("woman")?Of(S):kNone);
    check(br::Load(work.wstring())&&br::ApplyEnabled(),L+"approved bundle: APPLY loads");
    check(Has(br::Status(),S.folder)&&Has(br::Status(),"(body "+std::to_string(S.bodyType)+")"),L+"load status names the folder and the body");
    {
        const std::string tampered=Tampered(S.program),bad=TamperedBinding(S.binding);
        Install(work,"APPLY\n",S.folder==std::string("man")?Files{&tampered,&S.binding}:kNone,S.folder==std::string("woman")?Files{&tampered,&S.binding}:kNone);
        check(!br::Load(work.wstring())&&!br::ApplyEnabled()&&!br::Enabled(),L+"modified program.ir: APPLY refused, nothing enabled");
        Install(work,"APPLY\n",S.folder==std::string("man")?Files{&S.program,&bad}:kNone,S.folder==std::string("woman")?Files{&S.program,&bad}:kNone);
        check(!br::Load(work.wstring())&&!br::ApplyEnabled(),L+"modified binding.dat: APPLY refused");
        // the same approved files in the other body's folder are refused (an approved bundle must sit in the folder of its body)
        Install(work,"APPLY\n",S.folder==std::string("woman")?Of(S):kNone,S.folder==std::string("man")?Of(S):kNone);
        check(!br::Load(work.wstring())&&!br::ApplyEnabled()&&Has(br::Status(),"wrong folder"),L+"approved bundle in the other body's folder: refused");
        Install(work,"OFF\n",S.folder==std::string("man")?Of(S):kNone,S.folder==std::string("woman")?Of(S):kNone);
        check(br::Load(work.wstring())&&!br::Enabled(),L+"mode OFF: loads, nothing enabled");
        Install(work,"PROBE\n",S.folder==std::string("man")?Of(S):kNone,S.folder==std::string("woman")?Of(S):kNone);
        check(br::Load(work.wstring())&&br::Enabled()&&!br::ApplyEnabled(),L+"mode PROBE: enabled, APPLY off");
    }
    // --- arm (cold path) with the approved bundle
    Install(work,"APPLY\n",S.folder==std::string("man")?Of(S):kNone,S.folder==std::string("woman")?Of(S):kNone);
    check(br::Load(work.wstring()),L+"reload APPLY");
    const auto catalog=br::RequiredCatalog();
    g_required=uint32_t(catalog.size());
    check(catalog.size()==S.owned,L+"required-helper catalog = the owned helpers of the approved bundle");
    const uint64_t rig=S.rig;
    std::vector<uint64_t> names(S.names);
    const uint32_t rigCount=S.count;
    // --- rig guard (cold path): the rig must have at least the 619-bone base and the bones the bundle reads and writes must have the
    // approved layout (names + parent names). Other bones (hair, accessories, garment dangles) and bone order do not matter. Each
    // refused arm publishes no plan (status says so).
    {
        auto refused=[&](std::span<const int16_t> parents,std::span<const uint64_t> rigNames,const char* label,const char* reason)
        {
            const bool ok=br::PrepareArm(rig,parents,rigNames,catalog);
            check(!ok&&Has(br::Status(),"arm refused")&&Has(br::Status(),reason),L+label);
        };
        auto accepted=[&](std::span<const int16_t> parents,std::span<const uint64_t> rigNames,const char* label)
        {
            const bool ok=br::PrepareArm(rig,parents,rigNames,catalog);
            check(ok&&Has(br::Status(),"arm plan prepared"),L+label);
        };
        refused({S.fx.parents.data(),294},{names.data(),294},"294-bone loading rig: arm refused (smaller than the merged player rig)","smaller");
        check(Has(br::Status(),"619"),L+"refusal status names the required bone count");
        refused({S.fx.parents.data(),618},{names.data(),618},"618 bones, one fewer than the base: arm refused","smaller");
        // equipment / customisation: hair-like chains under Head and bones of any other kind are extra bones, never a reason to refuse
        {
            std::vector<uint64_t> hair(names);std::vector<int16_t> hairParents(S.fx.parents);
            for(uint32_t i=0;i<26;++i){hair.push_back(0xABC000ull+i);hairParents.push_back(int16_t(i<7?1:int(hair.size())-8));}
            accepted(hairParents,hair,"619 base bones + 26 extra hair-like bones: arm accepted");
            std::vector<uint64_t> front(hair);std::vector<int16_t> frontParents(hairParents);
            std::reverse(front.begin(),front.end()); // every bone at a different index: the plan is built by name
            std::vector<int16_t> remapped(frontParents.size());
            const int32_t last=int32_t(frontParents.size())-1;
            for(int32_t i=0;i<=last;++i){const int32_t old=last-i;const int32_t p=frontParents[old];remapped[i]=int16_t(p<0?-1:last-p);}
            accepted(remapped,front,"the same rig in reverse bone order: arm accepted (index independent)");
        }
        {
            std::vector<uint64_t> swapped(names);std::swap(swapped[rigCount-1],swapped[rigCount-2]);
            accepted(S.fx.parents,swapped,"two leaf bones outside the bundle swapped: arm accepted");
            std::vector<int16_t> reparented(S.fx.parents);reparented[rigCount-1]=int16_t(reparented[rigCount-1]==1?2:1);
            accepted(reparented,names,"a bone outside the bundle with another parent: arm accepted");
        }
        // a bone the bundle reads and writes: another parent, or absent from the rig
        {
            size_t owned=0;for(;owned<names.size();++owned)if(names[owned]==catalog[0])break;
            check(owned<names.size(),L+"test setup: an owned helper bone is in the rig");
            std::vector<int16_t> reparented(S.fx.parents);reparented[owned]=int16_t(reparented[owned]==0?1:0);
            refused(reparented,names,"an owned helper bone with another parent: arm refused","differ from the approved layout");
            std::vector<uint64_t> renamed(names);renamed[owned]=0xDEADBEEFull;
            refused(S.fx.parents,renamed,"an owned helper bone missing from the rig: arm refused","differ from the approved layout");
            // the bone above the owned bone (its parent chain is part of the signature)
            const size_t parent=size_t(S.fx.parents[owned]);
            std::vector<int16_t> grand(S.fx.parents);grand[parent]=int16_t(grand[parent]==0?1:0);
            refused(grand,names,"the parent of an owned helper bone has another parent: arm refused","differ from the approved layout");
        }
        // arm cyberware layouts (mm/BodyHelperAdmission.hpp kRigLayouts): extra group bones above some owned helpers
        {
            namespace ha=utpp::mm::helperadmission;
            std::vector<uint64_t> strong(names);std::vector<int16_t> strongParents(S.fx.parents);
            const bool built=Regroup(strong,strongParents,"l_elbow_bend_A_mscl_Offset_GRP","LeftForeArm",{"l_elbow_bend_A_mscl_JNT","l_elbow_bend_B_mscl_JNT"})&&
                Regroup(strong,strongParents,"l_elbow_back_mscl_Offset_GRP","LeftForeArm",{"l_elbow_back_mscl_JNT"})&&
                Regroup(strong,strongParents,"r_elbow_bend_A_mscl_Offset_GRP","RightForeArm",{"r_elbow_bend_A_mscl_JNT","r_elbow_bend_B_mscl_JNT"})&&
                Regroup(strong,strongParents,"r_elbow_back_mscl_Offset_GRP","RightForeArm",{"r_elbow_back_mscl_JNT"});
            check(built,L+"test setup: strong-arms regrouping of the rig");
            accepted(strongParents,strong,"strong-arms rig (six elbow helpers under group bones): arm accepted");
            check(Has(br::Status(),"rig layout strong arms"),L+"status names the rig layout in force (strong arms)");
            std::vector<uint64_t> launcher(names);std::vector<int16_t> launcherParents(S.fx.parents);
            check(LauncherRig(launcher,launcherParents),
                  L+"test setup: launcher regrouping of the rig (with two plate bones under the forearm twist helpers)");
            accepted(launcherParents,launcher,"launcher rig (three left wrist helpers under group bones): arm accepted");
            check(Has(br::Status(),"rig layout projectile launcher"),L+"status names the rig layout in force (projectile launcher)");
            std::vector<uint64_t> extra(strong);std::vector<int16_t> extraParents(strongParents);
            check(Regroup(extra,extraParents,"r_wrist_A_mscl_Offset_GRP","r_Wrist_2_JNT",{"r_wrist_A_mscl_JNT"}),L+"test setup: one more regrouped helper");
            refused(extraParents,extra,"strong-arms rig with one more regrouped helper: arm refused","differ from the approved layouts");
            check(Has(br::Status(),"strong arms")&&Has(br::Status(),"projectile launcher"),L+"refusal status lists the approved layouts of the body");
            accepted(S.fx.parents,names,"base rig after a cyberware rig: arm accepted");
            check(Has(br::Status(),"rig layout base"),L+"status names the base rig layout");
        }
        std::vector<int16_t> parentsOutOfRange(S.fx.parents);parentsOutOfRange[5]=int16_t(rigCount);
        check(!br::PrepareArm(rig,parentsOutOfRange,names,catalog),L+"a parent index outside the rig: arm refused");
    }
    check(br::PrepareArm(rig,S.fx.parents,names,catalog),L+"PrepareArm accepts the merged player rig");

    // --- hot path state
    std::vector<float>& original=S.original;
    Bind(S,bones.data(),rigCount);g_hot.armed.store(true);
    check(earlyruntime::CurrentOwner()==earlyruntime::Owner::FK,L+"session owner is FK (runtime start state; the plugin selects the owner at load)");

    // 1) FK owner (off switch / rig fallback), this body, third person, complete receipt -> exactly the owned helper records are written
    {
        int64_t now=publish(true,S.bodyType,1.f,-1);
        const bool ok=call(ReceiptAt(now,true),now);
        check(ok&&changed()==S.owned,L+"FK owner, TPP, complete receipt: the owned helper records written");
        CheckReference(S,bones,L+"Evaluate vs reference");
        check(br::ReadCounters().applied>=1&&br::ReadCounters().appliedRecords>=S.owned,L+"applied counters report the write");
        // a second Evaluate of the already corrected buffer: the patch is built from it, so it must not change anything further
        std::vector<float> once=bones;now=publish(true,S.bodyType,1.f,-1);
        check(call(ReceiptAt(now,true),now)&&std::memcmp(once.data(),bones.data(),once.size()*4)==0,L+"idempotent: re-running on the corrected pose changes nothing");
        restore();
    }
    // 2) negative controls: every guard leaves the buffer untouched and is counted under its own reason
    {
        const auto before=br::ReadCounters();
        int64_t now=publish(true,O.bodyType,1.f,-1);  // the other body (its bundle is not loaded)
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"other body: no write");
        now=publish(true,-1,1.f,-1);                  // unknown body
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"unknown body: no write");
        now=publish(false,S.bodyType,1.f,-1);         // first person
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"first-person view (perspective gate closed): no write");
        now=publish(true,S.bodyType,1.f,-1);
        check(!call(ReceiptAt(now,false),now)&&changed()==0,L+"incomplete mapping-cycle receipt: no write");
        now=publish(true,S.bodyType,0.f,-1);          // MM weight 0
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"pose weight 0: no write");
        now=publish(true,S.bodyType,1.f,-g_hz*60);    // stale pose snapshot
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"stale pose snapshot: no write");
        now=publish(true,S.bodyType,1.f,-1);
        g_hot.mmActive.store(false);
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"motion matching inactive: no write");
        g_hot.mmActive.store(true);
        g_hot.fault.store(true);
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"fault latched: no write");
        g_hot.fault.store(false);
        ragdoll::g_episode.Begin(0.0);ragdoll::g_episode.Tick(true,0.1);
        check(ragdoll::GameOwned(),L+"test setup: ragdoll episode owns the pose");
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"ragdoll episode (engine owns the pose): no write");
        ragdoll::g_episode.Abort(5.0);
        check(!ragdoll::GameOwned(),L+"test setup: ragdoll episode released");
        float* misaligned=bones.data();
        check(!br::Evaluate(S.desc,reinterpret_cast<uint8_t*>(misaligned)+2,rigCount,rig,ReceiptAt(now,true),now)&&changed()==0,L+"bone buffer identity mismatch: no write");
        check(!br::Evaluate(S.desc,reinterpret_cast<uint8_t*>(bones.data()),rigCount,rig+1,ReceiptAt(now,true),now)&&changed()==0,L+"rig identity mismatch: no write");
        const auto after=br::ReadCounters();
        check(after.rejectReason[6]>=before.rejectReason[6]+4,L+"body / weight / stale snapshot rejections counted under 'body'");
        check(after.rejectReason[4]>=before.rejectReason[4]+1,L+"first-person rejection counted under 'perspective'");
        check(after.rejectReason[5]>=before.rejectReason[5]+1,L+"receipt rejection counted under 'receipt'");
        check(after.rejectReason[1]>=before.rejectReason[1]+1,L+"ragdoll rejection counted under 'ragdoll'");
        check(after.applied==before.applied,L+"no negative control produced a write");
    }
    // 2b) identity and permission-callback negative controls: the hot gate and the final recheck inside Commit each leave the buffer untouched
    {
        auto before=br::ReadCounters();
        int64_t now=publish(true,S.bodyType,1.f,-1);
        // another descriptor with the same rig, bone count and tag
        uint8_t otherDesc[64]{};std::memcpy(otherDesc,S.desc,sizeof S.desc);
        check(!br::Evaluate(otherDesc,reinterpret_cast<uint8_t*>(bones.data()),rigCount,rig,ReceiptAt(now,true),now)&&changed()==0,L+"different descriptor (same rig, count, tag): no write");
        check(!br::Evaluate(S.desc,reinterpret_cast<uint8_t*>(bones.data()),rigCount-1,rig,ReceiptAt(now,true),now)&&changed()==0,L+"wrong bone count: no write");
        check(!br::Evaluate(nullptr,reinterpret_cast<uint8_t*>(bones.data()),rigCount,rig,ReceiptAt(now,true),now)&&changed()==0,L+"null descriptor: no write");
        auto mid=br::ReadCounters();
        check(mid.rejectReason[3]>=before.rejectReason[3]+3,L+"descriptor / count identity rejections counted under 'identity'");
        // the hot gate does not look at the tag or at the descriptor's own buffer fields: those are rechecked inside Commit right before the write
        const uint64_t goodTag=*reinterpret_cast<uint64_t*>(S.desc+kDescTagOff);
        *reinterpret_cast<uint64_t*>(S.desc+kDescTagOff)=goodTag^0x5555ull;
        now=publish(true,S.bodyType,1.f,-1);
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"descriptor tag is neither track A nor B: permission recheck refuses, no write");
        *reinterpret_cast<uint64_t*>(S.desc+kDescTagOff)=goodTag;
        std::vector<float> otherBones(bones);
        *reinterpret_cast<float**>(S.desc+kDescBonesOff)=otherBones.data();
        now=publish(true,S.bodyType,1.f,-1);
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"descriptor points at another bone buffer: permission recheck refuses, no write");
        *reinterpret_cast<float**>(S.desc+kDescBonesOff)=bones.data();
        *reinterpret_cast<uint32_t*>(S.desc+kDescCountOff)=rigCount-1;
        now=publish(true,S.bodyType,1.f,-1);
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"descriptor count changed: permission recheck refuses, no write");
        *reinterpret_cast<uint32_t*>(S.desc+kDescCountOff)=rigCount;
        auto afterCtl=br::ReadCounters();
        check(afterCtl.commitRejected>=mid.commitRejected+3,L+"the three descriptor rechecks are counted as commit rejections");
        check(afterCtl.applied==before.applied,L+"no identity / permission control produced a write");
        // and with everything restored the same call writes
        now=publish(true,S.bodyType,1.f,-1);
        check(call(ReceiptAt(now,true),now)&&changed()==S.owned,L+"descriptor restored: writes again");
        restore();
    }
    // 3) the same state writes again once the guards are satisfied (the controls did not latch anything)
    {
        int64_t now=publish(true,S.bodyType,1.f,-1);
        check(call(ReceiptAt(now,true),now)&&changed()==S.owned,L+"guards satisfied again: writes again");
        restore();
    }
    // 4) PROBE computes a proposal but never writes
    {
        Install(work,"PROBE\n",S.folder==std::string("man")?Of(S):kNone,S.folder==std::string("woman")?Of(S):kNone);g_hot.armed.store(false);
        check(br::Load(work.wstring())&&br::PrepareArm(rig,S.fx.parents,names,br::RequiredCatalog()),L+"PROBE reload and arm");
        g_hot.armed.store(true);
        const auto before=br::ReadCounters();
        int64_t now=publish(true,S.bodyType,1.f,-1);
        check(call(ReceiptAt(now,true),now)&&changed()==0&&br::ReadCounters().applied==before.applied,L+"PROBE: proposal only, no record written");
    }
    // 5) Disable (fault handler path) stops everything
    {
        Install(work,"APPLY\n",S.folder==std::string("man")?Of(S):kNone,S.folder==std::string("woman")?Of(S):kNone);g_hot.armed.store(false);
        check(br::Load(work.wstring())&&br::PrepareArm(rig,S.fx.parents,names,br::RequiredCatalog()),L+"APPLY reload and arm");
        g_hot.armed.store(true);br::Disable();
        int64_t now=publish(true,S.bodyType,1.f,-1);
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"after Disable: no write");
    }
    // 6) a refused arm leaves no plan: every call is counted as identity (not gate) and writes nothing
    {
        Install(work,"APPLY\n",S.folder==std::string("man")?Of(S):kNone,S.folder==std::string("woman")?Of(S):kNone);g_hot.armed.store(false);
        check(br::Load(work.wstring()),L+"APPLY reload for the no-plan control");
        check(!br::PrepareArm(rig,{S.fx.parents.data(),294},{names.data(),294},br::RequiredCatalog()),L+"arm refused on the 294-bone rig");
        g_hot.armed.store(true);
        const auto before=br::ReadCounters();
        int64_t now=publish(true,S.bodyType,1.f,-1);
        check(!call(ReceiptAt(now,true),now)&&changed()==0,L+"no plan (refused arm): no write");
        const auto after=br::ReadCounters();
        check(after.rejectReason[3]==before.rejectReason[3]+1&&after.rejectReason[2]==before.rejectReason[2],L+"a missing plan is counted as identity, not gate");
        g_hot.armed.store(false);
        check(br::PrepareArm(rig,S.fx.parents,names,br::RequiredCatalog()),L+"re-arm with the real rig after a refusal");
        g_hot.armed.store(true);
        now=publish(true,S.bodyType,1.f,-1);
        check(call(ReceiptAt(now,true),now)&&changed()==S.owned,L+"a refusal does not latch: the approved rig writes again");
        restore();
    }
    // 7) the same rig with 26 extra bones (hair-like chains): it arms and writes the same records (equipment / customisation independence)
    {
        const uint32_t extra=26,extCount=rigCount+extra;
        std::vector<uint64_t> extNames(names);std::vector<int16_t> extParents(S.fx.parents);
        std::vector<float> ext(original);ext.resize(size_t(extCount)*12,0.f);
        for(uint32_t i=0;i<extra;++i)
        {
            extNames.push_back(0xABC000ull+i);extParents.push_back(int16_t(i<7?1:int(extNames.size())-8));
            float* r=&ext[size_t(rigCount+i)*12];r[7]=1.f;r[8]=r[9]=r[10]=1.f;
        }
        g_hot.armed.store(false);
        Bind(S,ext.data(),extCount);
        check(br::PrepareArm(rig,extParents,extNames,br::RequiredCatalog()),L+"rig with 26 extra bones: arm accepted");
        g_hot.armed.store(true);
        int64_t now=publish(true,S.bodyType,1.f,-1);
        const bool ok=br::Evaluate(S.desc,reinterpret_cast<uint8_t*>(ext.data()),extCount,rig,ReceiptAt(now,true),now);
        ext.resize(size_t(rigCount)*12);
        check(ok&&Changed(S,ext)==S.owned,L+"rig with 26 extra bones: the same helper records are written");
        CheckReference(S,ext,L+"extra-bones rig vs reference");
        g_hot.armed.store(false);
        Bind(S,bones.data(),rigCount);
    }
    restore();
}

// Both bundles together: each body gets its own bundle, a missing / unapproved / refused bundle of one body leaves the other working,
// and the rig alone can not select the body (the man and woman rigs have the same bundle layout; the pose snapshot decides).
void Cross(Body& man,Body& woman,const fs::path& work)
{
    const std::string manBad=Tampered(man.program),womanBad=Tampered(woman.program);
    for(Body* rigBody:{&man,&woman})
    {
        Body& R=*rigBody;
        const std::string L=std::string("both bundles, live rig of the ")+R.label+": ";
        std::vector<float>& bones=R.fx.bones;
        auto reset=[&]{bones=R.original;};
        // loads the given bundle files, arms on R's rig, publishes the given body and evaluates once; returns whether it wrote
        std::string loadStatus; // status right after Load (PrepareArm replaces it)
        auto run=[&](Files m,Files w,int bodyType,std::vector<float>& out)
        {
            out=R.original;g_hot.armed.store(false);
            Install(work,"APPLY\n",m,w);
            const bool loaded=br::Load(work.wstring());loadStatus=br::Status();
            if(!loaded||!br::ApplyEnabled())return false;
            Bind(R,bones.data(),R.count);
            if(!br::PrepareArm(R.rig,R.fx.parents,R.names,br::RequiredCatalog()))return false;
            g_required=uint32_t(br::RequiredCatalog().size());
            g_hot.armed.store(true);
            reset();
            const int64_t now=Publish(R,true,bodyType,1.f,-1);
            const bool ok=Call(R,bones,R.count,ReceiptAt(now,true),now);
            out=bones;reset();
            return ok&&Changed(R,out)==(bodyType==kBodyMan?man.owned:woman.owned);
        };
        std::vector<float> onlyMan,onlyWoman,both,none;
        check(run(Of(man),kNone,kBodyMan,onlyMan),L+"man bundle only, man body: writes");
        check(run(kNone,Of(woman),kBodyWoman,onlyWoman),L+"woman bundle only, woman body: writes (the man bundle folder is absent)");
        check(!run(Of(man),kNone,kBodyWoman,none)&&Changed(R,none)==0,L+"man bundle only, woman body: no write");
        check(!run(kNone,Of(woman),kBodyMan,none)&&Changed(R,none)==0,L+"woman bundle only, man body: no write");
        check(onlyMan!=onlyWoman,L+"the two bundles produce different records on the same pose (the selection below is meaningful)");
        check(run(Of(man),Of(woman),kBodyMan,both)&&both==onlyMan,L+"both bundles, man body: exactly the man bundle's records");
        check(run(Of(man),Of(woman),kBodyWoman,both)&&both==onlyWoman,L+"both bundles, woman body: exactly the woman bundle's records");
        check(!run(Of(man),Of(woman),-1,none)&&Changed(R,none)==0,L+"both bundles, unknown body: no write");
        // one bundle unusable: the other body keeps working, the broken body writes nothing
        {
            const Files badMan{&manBad,&man.binding},badWoman{&womanBad,&woman.binding};
            check(run(badMan,Of(woman),kBodyWoman,both)&&both==onlyWoman,L+"man bundle modified: the woman bundle still loads and writes");
            check(Has(loadStatus,"skipped")&&Has(loadStatus,"man:"),L+"load status reports the skipped man bundle");
            check(!run(badMan,Of(woman),kBodyMan,none)&&Changed(R,none)==0,L+"man bundle modified: man body writes nothing");
            check(run(Of(man),badWoman,kBodyMan,both)&&both==onlyMan,L+"woman bundle modified: the man bundle still loads and writes");
            check(!run(Of(man),badWoman,kBodyWoman,none)&&Changed(R,none)==0,L+"woman bundle modified: woman body writes nothing");
            g_hot.armed.store(false);
            Install(work,"APPLY\n",badMan,badWoman);
            check(!br::Load(work.wstring())&&!br::Enabled(),L+"both bundles modified: nothing loads");
            // man files in the woman folder (and vice versa): refused, the correctly placed bundle is unaffected
            check(run(Of(man),Of(man),kBodyMan,both)&&both==onlyMan,L+"man bundle also in the woman folder: that copy is refused, the man bundle works");
            check(Has(loadStatus,"wrong folder"),L+"load status says wrong folder");
        }
        // the required-helper catalog is the union of the loaded bundles: the woman list is part of the man list, so one list serves both
        {
            g_hot.armed.store(false);
            Install(work,"APPLY\n",Of(man),kNone);br::Load(work.wstring());const auto cm=br::RequiredCatalog();
            Install(work,"APPLY\n",kNone,Of(woman));br::Load(work.wstring());const auto cw=br::RequiredCatalog();
            Install(work,"APPLY\n",Of(man),Of(woman));br::Load(work.wstring());const auto cb=br::RequiredCatalog();
            bool womanInMan=true;for(const uint64_t h:cw)if(std::find(cm.begin(),cm.end(),h)==cm.end())womanInMan=false;
            check(cm.size()==man.owned&&cw.size()==woman.owned&&womanInMan&&cb.size()==cm.size(),L+"required-helper catalog: the man list, the woman list (part of it) and their union for both bundles");
        }
        reset();
    }
}

// Host (v1) publishes carry the body the script reported (mm::integ::SetKnownBody, sent by motiondriver::SetRigBody) through the same
// stamp the host uses (mm::integ::StampHostIdentity). The recompute is admitted on them exactly like on a driver pose; an unknown body
// stays rejected. The coverage counters attribute every call to the writers of its core write record (mm/CoreWriteRecord.hpp).
int64_t PublishHost(const Body& b,float weight)
{
    LARGE_INTEGER now{};QueryPerformanceCounter(&now);
    g_hot.perspectiveWrite.Publish(true,now.QuadPart);
    mm::integ::PoseSnapshot snap;snap.rig=b.rig;snap.weight=weight;snap.publishTicks=now.QuadPart-1;
    snap.bodyType=7;snap.source=mm::integ::kPoseSourceDriver; // a reused snapshot: the stamp must replace both
    mm::integ::StampHostIdentity(snap);
    g_mmPose.Publish(snap);
    return now.QuadPart;
}
void HostPublished(Body& man,Body& woman,const fs::path& work)
{
    namespace cw=mm::corewrite;
    for(Body* live:{&man,&woman})
    {
        Body& R=*live;Body& O=live==&man?woman:man;
        const std::string L=std::string("host publish, live body ")+R.label+": ";
        std::vector<float>& bones=R.fx.bones;
        // arm with the given bundles on R's rig
        auto arm=[&](Files m,Files w)
        {
            g_hot.armed.store(false);Install(work,"APPLY\n",m,w);
            const bool ok=br::Load(work.wstring())&&br::ApplyEnabled();
            bones=R.original;Bind(R,bones.data(),R.count);
            g_required=uint32_t(br::RequiredCatalog().size()); // the receipt covers the armed catalog (the loaded bundles' union)
            const bool armed=ok&&br::PrepareArm(R.rig,R.fx.parents,R.names,br::RequiredCatalog());
            g_hot.armed.store(true);g_hot.mmActive.store(true);
            return armed;
        };
        auto evaluateHost=[&](float weight,uint32_t writers)
        {
            bones=R.original;
            cw::Begin();cw::MarkPlayerCall();
            for(uint32_t w=0;w<cw::kWriterCount;++w)if(writers&(1u<<w))cw::Mark(cw::Writer(w));
            const int64_t now=PublishHost(R,weight);
            const bool ok=Call(R,bones,R.count,ReceiptAt(now,true),now);
            check((cw::Current()&cw::kEvaluated)!=0,L+"Evaluate marks the call as evaluated in the core write record");
            return ok;
        };
        const uint32_t host=cw::Bit(cw::kHost);
        // the stamp itself
        {
            mm::integ::SetKnownBody(R.bodyType);
            mm::integ::PoseSnapshot s;s.bodyType=-1;s.source=mm::integ::kPoseSourceDriver;mm::integ::StampHostIdentity(s);
            check(s.bodyType==R.bodyType&&s.source==mm::integ::kPoseSourceHost,L+"host stamp: reported body, host source");
            mm::integ::SetKnownBody(5);mm::integ::StampHostIdentity(s);
            check(mm::integ::KnownBody()==-1&&s.bodyType==-1,L+"an invalid reported body is stored as unknown (-1)");
        }
        // 1) only R's bundle loaded, R reported: the host pose is admitted and commits the reference records
        check(arm(R.folder==std::string("man")?Of(R):kNone,R.folder==std::string("woman")?Of(R):kNone),L+"arm with this body's bundle");
        {
            mm::integ::SetKnownBody(R.bodyType);
            const auto before=br::ReadCoverage();
            check(evaluateHost(1.f,host)&&Changed(R,bones)==R.owned,L+"host pose, body reported: the owned helper records written");
            CheckReference(R,bones,L+"host pose vs reference");
            const auto after=br::ReadCoverage();
            check(after.byWriter[cw::kHost][size_t(br::Outcome::Committed)]==before.byWriter[cw::kHost][size_t(br::Outcome::Committed)]+1,
                  L+"coverage: the commit is counted under the host writer");
            check(after.calls==before.calls+1,L+"coverage: one call counted");
        }
        // 2) negative controls on host poses: unknown body, the other body (its bundle is not loaded), weight 0
        {
            const auto before=br::ReadCoverage();
            mm::integ::SetKnownBody(-1);
            check(!evaluateHost(1.f,host)&&Changed(R,bones)==0,L+"host pose, body not reported (-1): no write");
            mm::integ::SetKnownBody(O.bodyType);
            check(!evaluateHost(1.f,host)&&Changed(R,bones)==0,L+"host pose, the other body reported (no bundle for it): no write");
            mm::integ::SetKnownBody(R.bodyType);
            check(!evaluateHost(0.f,host)&&Changed(R,bones)==0,L+"host pose at weight 0: no write");
            const auto after=br::ReadCoverage();
            check(after.byWriter[cw::kHost][size_t(br::Outcome::Body)]==before.byWriter[cw::kHost][size_t(br::Outcome::Body)]+3,
                  L+"coverage: the three refusals are counted as 'body' under the host writer");
            check(after.byWriter[cw::kHost][size_t(br::Outcome::Committed)]==before.byWriter[cw::kHost][size_t(br::Outcome::Committed)],
                  L+"coverage: no commit counted for the refusals");
        }
        // 3) both bundles loaded, the reported body changes during the session: each host pose gets exactly the bundle of the reported body
        check(arm(Of(man),Of(woman)),L+"arm with both bundles");
        {
            std::vector<float> asR,asO,again;
            mm::integ::SetKnownBody(R.bodyType);
            check(evaluateHost(1.f,host)&&Changed(R,bones)==R.owned,L+"both bundles, body reported as this body: writes");
            asR=bones;
            mm::integ::SetKnownBody(O.bodyType);
            check(evaluateHost(1.f,host)&&Changed(R,bones)==O.owned,L+"both bundles, body changed to the other body: that body's helper records written");
            asO=bones;
            check(asR!=asO,L+"the body change switches the bundle (different records on the same pose)");
            mm::integ::SetKnownBody(R.bodyType);
            check(evaluateHost(1.f,host)&&bones==asR,L+"body changed back: exactly the first bundle's records again");
            // the host records equal those of a driver pose of the same body (the existing driver path)
            const int64_t now=Publish(R,true,R.bodyType,1.f,-1);bones=R.original;
            check(Call(R,bones,R.count,ReceiptAt(now,true),now)&&bones==asR,L+"host and driver pose of the same body write the same records");
        }
        // 4) coverage per writer: several writers in one call, no writer, weight-0 writers with MM inactive, calls that never reach Evaluate
        {
            mm::integ::SetKnownBody(R.bodyType);
            auto at=[](const br::Coverage& c,size_t w,br::Outcome o){return c.byWriter[w][size_t(o)];};
            auto before=br::ReadCoverage();
            check(evaluateHost(1.f,host|cw::Bit(cw::kNeckGuard)),L+"host + neck guard in one call: commits");
            auto after=br::ReadCoverage();
            check(at(after,cw::kHost,br::Outcome::Committed)==at(before,cw::kHost,br::Outcome::Committed)+1&&
                  at(after,cw::kNeckGuard,br::Outcome::Committed)==at(before,cw::kNeckGuard,br::Outcome::Committed)+1&&
                  after.calls==before.calls+1,L+"coverage: one call with two writers is counted once per writer and once in calls");
            before=after;
            check(evaluateHost(1.f,0),L+"no writer marked: still commits (the recompute does not depend on the record)");
            after=br::ReadCoverage();
            check(at(after,br::kNoWriter,br::Outcome::Committed)==at(before,br::kNoWriter,br::Outcome::Committed)+1,
                  L+"coverage: a call without a core write is counted under 'none'");
            before=after;
            g_hot.mmActive.store(false);
            check(!evaluateHost(0.f,cw::Bit(cw::kVaultTorso)),L+"vault torso at weight 0 (MM inactive): no write");
            g_hot.mmActive.store(true);
            after=br::ReadCoverage();
            check(at(after,cw::kVaultTorso,br::Outcome::Gate)==at(before,cw::kVaultTorso,br::Outcome::Gate)+1,
                  L+"coverage: the weight-0 writer is counted under 'gate'");
            before=after;
            br::NoteNotEvaluated(cw::Bit(cw::kVehicleGuards)|cw::kPlayerCall);
            after=br::ReadCoverage();
            check(at(after,cw::kVehicleGuards,br::Outcome::NotEvaluated)==at(before,cw::kVehicleGuards,br::Outcome::NotEvaluated)+1&&
                  after.calls==before.calls+1,L+"coverage: a call that never reached Evaluate is counted under 'noeval'");
        }
        mm::integ::SetKnownBody(-1);
        bones=R.original;g_hot.armed.store(false);
    }
}

// Weight-0 writers (vehicle transition, vehicle guards, neck cut, vault torso): the FK detour opens a window (mm/CoreWriteRecord.hpp
// kZeroWindow); inside it a written call is recomputed keeping the engine's deviation from the graph measured on the call before, a call
// no layer wrote is only measured, and after a written run the deviation fades back to the engine's live one (mm/BodyHelperCarry.hpp).
void RotateZ(float* r,float deg)
{
    const float h=deg*3.14159265f/360.f;const float qx=r[4],qy=r[5],qz=r[6],qw=r[7];const float s=std::sin(h),c=std::cos(h);
    r[4]=c*qx+s*qy;r[5]=c*qy-s*qx;r[6]=c*qz+s*qw;r[7]=c*qw-s*qz; // (0,0,s,c) * q
}
double Dist(const float* a,const float* b){return std::sqrt(std::pow(a[0]-b[0],2)+std::pow(a[1]-b[1],2)+std::pow(a[2]-b[2],2));}
void ZeroWeightWriters(Body& man,Body& woman,const fs::path& work)
{
    namespace cw=mm::corewrite;
    auto at=[](const br::Coverage& c,size_t w,br::Outcome o){return c.byWriter[w][size_t(o)];};
    for(Body* live:{&man,&woman})
    {
        Body& R=*live;
        const std::string L=std::string("weight-0 writers, ")+R.label+": ";
        std::vector<float>& bones=R.fx.bones;
        g_hot.armed.store(false);
        Install(work,"APPLY\n",R.folder==std::string("man")?Of(R):kNone,R.folder==std::string("woman")?Of(R):kNone);
        check(br::Load(work.wstring())&&br::ApplyEnabled(),L+"APPLY loads");
        bones=R.original;Bind(R,bones.data(),R.count);
        g_required=uint32_t(br::RequiredCatalog().size());
        const auto catalog=br::RequiredCatalog();
        check(br::PrepareArm(R.rig,R.fx.parents,R.names,catalog),L+"arm");
        g_hot.armed.store(true);g_hot.mmActive.store(true);mm::integ::SetKnownBody(-1);
        check(br::ZeroWriterRecompute(),L+"the switch is on by default");
        // plain graph records of the current buffer (published path: driver pose, weight 1); also resets the carried offset to identity
        auto graph=[&](const std::vector<float>& in)
        {
            bones=in;cw::Begin();cw::MarkPlayerCall();cw::Mark(cw::kDriver);
            const int64_t now=Publish(R,true,R.bodyType,1.f,-1);
            check(Call(R,bones,R.count,ReceiptAt(now,true),now),L+"test setup: the published path writes the graph");
            return bones;
        };
        const std::vector<float> graphOriginal=graph(R.original);
        std::vector<uint32_t> owned;
        for(uint32_t i=0;i<R.count;++i)if(std::memcmp(&graphOriginal[size_t(i)*12],&R.original[size_t(i)*12],48)!=0)owned.push_back(i);
        // an owned helper whose engine value gets a deviation from the graph, and a core bone the writer turns
        size_t hk=R.count;for(size_t i=0;i<R.names.size()&&i<R.count;++i)if(R.names[i]==catalog[0])hk=i;
        size_t core=R.count;for(size_t i=0;i<R.names.size()&&i<R.count;++i)if(R.names[i]==mm::integ::CNameHash("LeftArm"))core=i;
        check(hk<R.count&&core<R.count&&!owned.empty(),L+"test setup: owned helper and left upper arm found");
        if(hk>=R.count||core>=R.count||owned.empty()){bones=R.original;g_hot.armed.store(false);continue;}
        // engine buffers: helpers as the graph of the unwritten pose, the owned helper moved by `cm`; a writer then turns the left upper arm by 8 deg
        auto engine=[&](bool written,float cm)
        {
            std::vector<float> b=graphOriginal;b[hk*12+0]+=cm*0.01f;if(written)RotateZ(&b[core*12],8.f);return b;
        };
        const std::vector<float> restIn1=engine(false,1.f),writtenIn1=engine(true,1.f),restIn2=engine(false,2.f),writtenIn0=engine(true,0.f);
        const std::vector<float> rest1=graph(restIn1),written1=graph(writtenIn1),rest2=graph(restIn2),written0=graph(writtenIn0);
        uint32_t turned=0;for(uint32_t i:owned)if(Dist(&written1[size_t(i)*12],&rest1[size_t(i)*12])>1e-4)++turned;
        std::printf("%s%zu owned records, %u move by more than 0.01 cm when the upper arm turns; owned helper deviation vs its graph %.5f m\n",
                    L.c_str(),owned.size(),turned,Dist(&restIn1[hk*12],&rest1[hk*12]));
        check(turned>0,L+"test setup: the turned upper arm moves helpers");
        // a running clock behind the real one (the commit checks its stamps against the real clock); camera stamps are set at the call time
        int64_t t=0;{LARGE_INTEGER q{};QueryPerformanceCounter(&q);t=q.QuadPart-15*g_hz;}
        auto advance=[&](int64_t ticks){t+=ticks;return t;};
        // one call: core write record (writers, window), snapshot at weight 0 with MM inactive, evaluated at `now`
        auto zcall=[&](const std::vector<float>& in,uint32_t writers,bool window,bool vehicle,bool tpp,int64_t now)
        {
            bones=in;cw::Begin();cw::MarkPlayerCall();
            for(uint32_t w=0;w<cw::kWriterCount;++w)if(writers&(1u<<w))cw::Mark(cw::Writer(w));
            if(window)cw::MarkZeroWindow(vehicle);
            g_hot.mmActive.store(false);
            PublishAt(R,tpp,R.bodyType,0.f,now-1,now);
            // as in game: the receipt is consumed with the camera's write permission, which the mounted vehicle camera withholds (Denied)
            auto receipt=ReceiptAt(now,true);if(!tpp)receipt.status=mm::mappingcycle::ConsumeStatus::Denied;
            const bool ok=Call(R,bones,R.count,receipt,now);
            g_hot.mmActive.store(true);
            return ok;
        };
        const int64_t hz=g_hz;
        const uint32_t vt=cw::Bit(cw::kVehicleTransition);
        // 1) a call no layer wrote, inside the window: measured only, nothing written
        {
            const auto before=br::ReadCoverage();
            check(zcall(restIn1,0,true,true,false,advance(hz/10))&&bones==restIn1,L+"call without a writer inside the window: nothing written");
            check(at(br::ReadCoverage(),br::kNoWriter,br::Outcome::Reference)==at(before,br::kNoWriter,br::Outcome::Reference)+1,
                  L+"coverage: counted as 'ref' under 'none'");
        }
        // 2) the vehicle transition turns the left upper arm: helpers recomputed with the engine's 1 cm deviation kept (no step at the border)
        double kept=0,worstOther=0,dev1=0;
        {
            const auto before=br::ReadCoverage();
            check(zcall(writtenIn1,vt,true,true,false,advance(hz/10)),
                  L+"vehicle transition call, vehicle camera in third person, MM inactive, weight 0: commits");
            for(uint32_t i:owned)if(i!=hk)worstOther=std::fmax(worstOther,Dist(&bones[size_t(i)*12],&written1[size_t(i)*12]));
            kept=Dist(&bones[hk*12],&written1[hk*12]);dev1=Dist(&restIn1[hk*12],&rest1[hk*12]);
            uint32_t moved=0;for(uint32_t i:owned)if(Dist(&bones[size_t(i)*12],&writtenIn1[size_t(i)*12])>1e-4)++moved;
            std::printf("%swritten call: %u owned records moved, deviation kept %.5f m (engine %.5f), other helpers vs graph max %.2e m\n",
                        L.c_str(),moved,kept,dev1,worstOther);
            check(moved>0,L+"the helpers the turned upper arm moves are recomputed");
            check(std::fabs(kept-dev1)<2e-4,L+"the engine's deviation of the owned helper is kept on the written frame");
            check(worstOther<1e-4,L+"the other helpers equal the graph of the written pose (no engine deviation there)");
            check(at(br::ReadCoverage(),cw::kVehicleTransition,br::Outcome::Committed)==at(before,cw::kVehicleTransition,br::Outcome::Committed)+1,
                  L+"coverage: the commit is counted under 'vehtrans'");
        }
        // 3) the next call is not written and the engine's deviation is 2 cm: written while fading, a quarter of the way (0.1 s of 0.4 s)
        {
            const auto before=br::ReadCoverage();
            const double alpha=0.1/double(mm::helpercarry::kFadeSeconds);
            check(zcall(restIn2,0,true,true,false,advance(hz/10)),L+"first call after the written run: commits (fade)");
            const double dev=Dist(&bones[hk*12],&rest2[hk*12]),dev2=Dist(&restIn2[hk*12],&rest2[hk*12]);
            std::printf("%sfade call: deviation %.5f m (carried %.5f, live %.5f, weight %.3f)\n",L.c_str(),dev,dev1,dev2,alpha);
            check(std::fabs(dev-(dev1+(dev2-dev1)*alpha))<3e-4,L+"fade: the deviation moves linearly from the carried one to the live one");
            check(at(br::ReadCoverage(),br::kNoWriter,br::Outcome::Fade)==at(before,br::kNoWriter,br::Outcome::Fade)+1,
                  L+"coverage: counted as 'fade' under 'none'");
        }
        // 4) after the fade time: measured only again, nothing written
        check(zcall(restIn2,0,true,true,false,advance(hz*35/100))&&bones==restIn2,L+"after the fade time: nothing written");
        // 5) the switch: off = the published path only, refused at the gate; on again = no stale reference used
        {
            auto before=br::ReadCoverage();
            br::SetZeroWriterRecompute(false);
            check(!br::ZeroWriterRecompute(),L+"switch off");
            check(!zcall(writtenIn1,vt,true,true,true,advance(hz/10))&&bones==writtenIn1,L+"switch off: the vehicle transition call writes nothing");
            check(!zcall(restIn1,0,true,true,true,advance(hz/10))&&bones==restIn1,L+"switch off: a call without a writer writes nothing");
            auto after=br::ReadCoverage();
            check(at(after,cw::kVehicleTransition,br::Outcome::Gate)==at(before,cw::kVehicleTransition,br::Outcome::Gate)+1&&
                  at(after,br::kNoWriter,br::Outcome::Gate)==at(before,br::kNoWriter,br::Outcome::Gate)+1,L+"switch off: both counted under 'gate'");
            br::SetZeroWriterRecompute(true);
            before=br::ReadCoverage();
            check(!zcall(writtenIn1,vt,true,true,false,advance(hz/10))&&bones==writtenIn1,L+"switched on again: no reference yet, nothing written");
            check(at(br::ReadCoverage(),cw::kVehicleTransition,br::Outcome::NoReference)==at(before,cw::kVehicleTransition,br::Outcome::NoReference)+1,
                  L+"coverage: counted as 'noref'");
        }
        // 6) perspective: no vehicle third-person flag and a first-person camera: nothing written
        {
            check(zcall(restIn1,0,true,true,false,advance(hz/10)),L+"reference call");
            const auto before=br::ReadCounters();
            check(!zcall(writtenIn1,vt,true,false,false,advance(hz/10))&&bones==writtenIn1,L+"no vehicle third-person flag, first-person camera: nothing written");
            check(br::ReadCounters().rejectReason[4]==before.rejectReason[4]+1,L+"counted as a perspective rejection");
        }
        // 6b) receipt: a Denied receipt counts only with the vehicle third-person flag on a zero route, and only when complete
        {
            check(zcall(restIn1,0,true,true,false,advance(hz/10)),L+"reference call (Denied receipt, vehicle third person)");
            auto before=br::ReadCounters();
            bones=writtenIn1;cw::Begin();cw::MarkPlayerCall();cw::Mark(cw::kVehicleTransition);cw::MarkZeroWindow(true);
            g_hot.mmActive.store(false);
            int64_t now=advance(hz/10);PublishAt(R,false,R.bodyType,0.f,now-1,now);
            auto incomplete=ReceiptAt(now,false);incomplete.status=mm::mappingcycle::ConsumeStatus::Denied;
            check(!Call(R,bones,R.count,incomplete,now)&&bones==writtenIn1,L+"Denied and incomplete receipt: nothing written");
            check(br::ReadCounters().rejectReason[5]==before.rejectReason[5]+1,L+"counted as a receipt rejection");
            for(const auto status:{mm::mappingcycle::ConsumeStatus::Stale,mm::mappingcycle::ConsumeStatus::MissingMain,
                                   mm::mappingcycle::ConsumeStatus::IdentityMismatch,mm::mappingcycle::ConsumeStatus::Incomplete})
            {
                bones=writtenIn1;cw::Begin();cw::MarkPlayerCall();cw::Mark(cw::kVehicleTransition);cw::MarkZeroWindow(true);
                now=advance(hz/100);PublishAt(R,false,R.bodyType,0.f,now-1,now);
                auto r=ReceiptAt(now,true);r.status=status;before=br::ReadCounters();
                check(!Call(R,bones,R.count,r,now)&&bones==writtenIn1&&br::ReadCounters().rejectReason[5]==before.rejectReason[5]+1,
                      L+"zero route: a stale, unmatched or incomplete receipt is refused");
            }
            g_hot.mmActive.store(true);
            // a published call with a Denied receipt: refused (the camera veto stands outside the zero route)
            bones=writtenIn0;cw::Begin();cw::MarkPlayerCall();cw::Mark(cw::kDriver);cw::MarkZeroWindow(true);
            now=advance(hz/10);PublishAt(R,true,R.bodyType,1.f,now-1,now);
            auto denied=ReceiptAt(now,true);denied.status=mm::mappingcycle::ConsumeStatus::Denied;
            before=br::ReadCounters();
            check(!Call(R,bones,R.count,denied,now)&&bones==writtenIn0&&br::ReadCounters().rejectReason[5]==before.rejectReason[5]+1,
                  L+"published call with a Denied receipt: refused as before");
        }
        // 7) every weight-0 writer is counted under its own row; the vault torso passes by the third-person camera
        for(const auto w:{cw::kVehicleTransition,cw::kVehicleGuards,cw::kNeckGuard,cw::kVaultTorso})
        {
            const bool vault=w==cw::kVaultTorso;
            zcall(restIn1,0,true,!vault,vault,advance(hz));
            const auto before=br::ReadCoverage();
            check(zcall(writtenIn1,cw::Bit(w),true,!vault,vault,advance(hz/10))&&std::fabs(Dist(&bones[hk*12],&written1[hk*12])-dev1)<2e-4,
                  L+cw::kWriterNames[w]+": commits with the deviation kept");
            check(at(br::ReadCoverage(),w,br::Outcome::Committed)==at(before,w,br::Outcome::Committed)+1,L+cw::kWriterNames[w]+": counted under its own writer");
        }
        // 8) after a published commit the carried offset is the identity: the written call equals the plain graph exactly
        {
            bones=writtenIn0;cw::Begin();cw::MarkPlayerCall();cw::Mark(cw::kDriver);
            const int64_t now=advance(hz/10);
            PublishAt(R,true,R.bodyType,1.f,now-1,now);
            check(Call(R,bones,R.count,ReceiptAt(now,true),now)&&bones==written0,L+"published call on the same pose: writes the graph");
            const std::vector<float> g=bones;
            check(zcall(writtenIn0,vt,true,true,false,advance(hz/10))&&bones==g,L+"after a published commit: the written call writes exactly the graph records");
        }
        // 9) a published pose and a weight-0 writer in the same call: the published path, counted under both writers
        {
            bones=writtenIn0;cw::Begin();cw::MarkPlayerCall();cw::Mark(cw::kDriver);cw::Mark(cw::kNeckGuard);cw::MarkZeroWindow(true);
            const int64_t now=Publish(R,true,R.bodyType,1.f,-1);
            const auto before=br::ReadCoverage();
            check(Call(R,bones,R.count,ReceiptAt(now,true),now)&&bones==written0,L+"driver + neck cut in one call: the published path writes the graph");
            const auto after=br::ReadCoverage();
            check(at(after,cw::kDriver,br::Outcome::Committed)==at(before,cw::kDriver,br::Outcome::Committed)+1&&
                  at(after,cw::kNeckGuard,br::Outcome::Committed)==at(before,cw::kNeckGuard,br::Outcome::Committed)+1,L+"counted under 'driver' and 'neck'");
        }
        bones=R.original;g_hot.armed.store(false);
    }
}

// Calls with the mark of the body's own lengths (mm/BodyHelperAdmission.hpp OwnLengths): the woman's helper constants follow the bone lengths
// in the records (mm/BodyHelperBlend.hpp): the lengths of the player rig take the path without the mesh-length bundle bit for bit, the lengths
// of her mesh the second bundle, and there is no step in between, nor at a pose the mod does not own or a call that can not be served.
void MeshLengths(Body& man,Body& R,const std::string& meshDir,const fs::path& work)
{
    namespace cw=mm::corewrite;
    const std::string L="mesh lengths: ";
    const std::string program=ReadAll(fs::path(meshDir)/"program.ir"),binding=ReadAll(fs::path(meshDir)/"binding.dat");
    std::map<uint64_t,std::array<double,6>> chain;
    {std::ifstream in(meshDir+"/lengths.txt");std::string h;while(in>>h){std::array<double,6> v{};for(auto& x:v)in>>x;chain[std::strtoull(h.c_str(),nullptr,16)]=v;}}
    check(!program.empty()&&!binding.empty()&&chain.size()>=8,L+"bundle and bone chain load");
    if(program.empty()||binding.empty()||chain.empty())return;
    const Files mesh{&program,&binding};
    std::vector<float>& bones=R.fx.bones;
    // `in` with the chain bones at a share of the way from the rig's lengths to the mesh's
    auto posed=[&](std::vector<float> in,double share)
    {
        for(uint32_t i=0;i<R.count;++i)if(const auto it=chain.find(R.names[i]);it!=chain.end())
            for(size_t k=0;k<3;++k)in[size_t(i)*12+k]=float(it->second[k]+share*(it->second[k+3]-it->second[k]));
        return in;
    };
    std::string loadStatus;
    auto armOnly=[&](Files m,Files w,Files x,const char* mode="APPLY\n")
    {
        g_hot.armed.store(false);Install(work,mode,m,w,x);
        const bool ok=br::Load(work.wstring());loadStatus=br::Status();
        bones=R.original;Bind(R,bones.data(),R.count);
        const auto catalog=br::RequiredCatalog();g_required=uint32_t(catalog.size());
        const bool armed=ok&&br::PrepareArm(R.rig,R.fx.parents,R.names,catalog);
        g_hot.armed.store(true);g_hot.mmActive.store(true);
        return armed;
    };
    // ... and one call in first person: nothing of the body is on screen
    auto arm=[&](Files m,Files w,Files x,const char* mode="APPLY\n")
    {
        const bool armed=armOnly(m,w,x,mode);
        const int64_t now=Publish(R,false,R.bodyType,1.f,-1);cw::Begin();Call(R,bones,R.count,ReceiptAt(now,true),now);
        return armed;
    };
    auto published=[&](const std::vector<float>& in,bool ownLengths=true)
    {
        bones=in;cw::Begin();cw::MarkPlayerCall();cw::Mark(cw::kDriver);if(ownLengths)cw::Mark(cw::kBodyLengths);
        const int64_t now=Publish(R,true,R.bodyType,1.f,-1);
        return Call(R,bones,R.count,ReceiptAt(now,true),now);
    };
    mm::integ::PoseSnapshot snap;
    auto query=[&](int64_t* at=nullptr)
    {
        const int64_t now=Publish(R,true,R.bodyType,1.f,-1);g_mmPose.Read(snap);if(at)*at=now;
        return br::QueryMeshLengths(snap,now);
    };
    const std::vector<float> rigPose=posed(R.original,0),halfPose=posed(R.original,.5),meshPose=posed(R.original,1);
    auto worst=[&](const std::vector<float>& a,const std::vector<float>& b)
    { double m=0;for(uint32_t i=0;i<R.count;++i)m=std::fmax(m,Dist(&a[size_t(i)*12],&b[size_t(i)*12]));return m; };

    // --- without the bundle: today's records, whatever the lengths are
    check(arm(kNone,Of(R),kNone)&&!br::MeshLengthsArmed()&&Has(loadStatus,"not available"),L+"no folder: the woman bundle loads and arms, the mesh lengths are not available");
    const auto catalog=br::RequiredCatalog();
    check(published(R.original),L+"no folder: writes");const std::vector<float> plainRecorded=bones;
    check(published(rigPose),L+"no folder: writes");const std::vector<float> plainRig=bones;
    check(published(meshPose),L+"no folder: writes");const std::vector<float> plainMesh=bones;
    check(query()==br::MeshLengths::NoBundle,L+"no folder: the query says so");
    // every unusable folder behaves the same
    {
        const std::string badProgram=Tampered(program),badBinding=TamperedBinding(binding);
        const std::pair<const char*,Files> bad[]={{"modified program",{&badProgram,&binding}},{"modified binding",{&program,&badBinding}},
            {"the rig-length bundle in its place",Of(R)},{"the man bundle in its place",Of(man)}};
        for(const auto& b:bad)
        {
            check(arm(kNone,Of(R),b.second)&&!br::MeshLengthsArmed()&&Has(loadStatus,"not available"),L+b.first+": refused, the woman bundle works alone");
            check(published(meshPose)&&bones==plainMesh&&published(rigPose)&&bones==plainRig&&query()==br::MeshLengths::NoBundle,L+b.first+": the records without the folder, bit for bit");
        }
        check(!arm(kNone,mesh,kNone)&&Has(loadStatus,"other bone lengths"),L+"the mesh-length bundle in the woman folder: refused");
        check(!arm(kNone,kNone,mesh)&&!br::Enabled(),L+"the mesh-length bundle alone: nothing loads");
        check(arm(Of(man),kNone,mesh)&&!br::MeshLengthsArmed()&&query()==br::MeshLengths::NoBundle,L+"with the man bundle only: not used");
        // PROBE loads bundles that are not approved, but never for the mesh's lengths
        const std::string otherRig=R.binding+"\n",otherMesh=binding+"\n"; // read alike, other bytes
        arm(kNone,Of(R),{&program,&otherMesh},"PROBE\n");check(Has(loadStatus,"mesh bone lengths is not approved"),L+"PROBE: a mesh-length bundle that is not approved is refused");
        arm(kNone,{&R.program,&otherRig},mesh,"PROBE\n");check(Has(loadStatus,"woman (not approved)")&&Has(loadStatus,"not the approved one of this body"),L+"PROBE: it does not join a rig-length bundle that is not approved");
    }
    // --- with the bundle
    check(arm(kNone,Of(R),mesh)&&br::MeshLengthsArmed()&&Has(loadStatus,"mesh bone lengths of woman: loaded"),L+"the bundle loads and arms with the woman bundle");
    check(br::RequiredCatalog()==catalog,L+"the required-helper catalog does not change");
    check(published(R.original)&&bones==plainRecorded&&published(rigPose)&&bones==plainRig,L+"the rig's lengths: the records without the bundle, bit for bit");
    // against the independent offline reference
    for(const auto& c:{std::pair<const std::vector<float>*,const char*>{&halfPose,"stand_armed.s1@0.50"},{&meshPose,"stand_armed.s1@1.00"}})
    {
        const auto expected=LoadExpected(meshDir,c.second);double mt=0,mq=0;uint32_t n=0;
        check(published(*c.first),L+c.second+": writes");
        for(uint32_t i=0;i<R.count;++i)
        {
            const auto it=expected.find(R.names[i]);if(it==expected.end())continue;
            const float* r=&bones[size_t(i)*12];const auto& e=it->second;++n;
            mt=std::fmax(mt,std::sqrt(std::pow(r[0]-e[0],2)+std::pow(r[1]-e[1],2)+std::pow(r[2]-e[2],2)));mq=std::fmax(mq,AngleDeg(r+4,e.data()+3));
        }
        std::printf("%s%s: %u records, max translation %.2e m, rotation %.4f deg\n",L.c_str(),c.second,n,mt,mq);
        check(n==R.owned&&mt<2e-5&&mq<0.005,L+c.second+": the records equal the offline reference (< 0.002 cm, < 0.005 deg)");
    }
    check(published(meshPose),L+"writes");const std::vector<float> graphMesh=bones;
    std::printf("%shelper records at the mesh's lengths, second bundle vs first: up to %.2f cm apart\n",L.c_str(),100*worst(graphMesh,plainMesh));
    check(worst(graphMesh,plainMesh)>0.005,L+"test setup: the two bundles place the helpers clearly apart on the mesh's lengths");
    // --- no step while the lengths change: 512 poses from the rig's lengths to the mesh's and back
    {
        double step=0;bool wrote=true;std::vector<float> last=plainRig;
        for(int i=1;i<=1024;++i){wrote=wrote&&published(posed(R.original,(i<=512?i:1024-i)/512.0));step=std::fmax(step,worst(bones,last));last=bones;}
        std::printf("%slargest step of a helper over 512 poses: %.4f cm\n",L.c_str(),100*step);
        check(wrote&&step<0.0005,L+"no helper moves by 0.05 cm or more between two poses");
        check(last==plainRig,L+"back at the rig's lengths: the first records again, bit for bit");
    }
    // --- a second arm uses the same data; PROBE writes nothing
    check(arm(Of(man),Of(R),mesh)&&br::MeshLengthsArmed()&&published(meshPose)&&bones==graphMesh&&published(rigPose)&&bones==plainRig,L+"both bodies loaded, armed again: the same records");
    {
        const int64_t now=Publish(R,true,man.bodyType,1.f,-1);bones=meshPose;
        cw::Begin();cw::Mark(cw::kBodyLengths);check(Call(R,bones,R.count,ReceiptAt(now,true),now),L+"man body on the same records: writes");const auto withMesh=bones;
        arm(Of(man),Of(R),kNone);const int64_t later=Publish(R,true,man.bodyType,1.f,-1);bones=meshPose;
        cw::Begin();cw::Mark(cw::kBodyLengths);check(Call(R,bones,R.count,ReceiptAt(later,true),later)&&bones==withMesh,L+"the man bundle never uses the woman's lengths");
    }
    check(arm(kNone,Of(R),mesh,"PROBE\n")&&!br::MeshLengthsArmed()&&query()==br::MeshLengths::Off,L+"PROBE: not offered");
    published(meshPose);check(bones==meshPose,L+"PROBE: writes nothing");

    // --- the query: ready only after a committed published call, and every reason
    {
        using Q=br::MeshLengths;
        g_hot.mmActive.store(true);
        check(arm(kNone,Of(R),mesh)&&query()==Q::HelpersNotWritten,L+"query: no call since the arm");
        check(published(rigPose)&&query()==Q::Ready,L+"query: ready after a committed call");
        auto with=[&](auto change,Q want,const char* what)
        {
            int64_t now=0;query(&now);change(snap,now);
            const auto got=br::QueryMeshLengths(snap,now);check(got==want,L+"query: "+what+" (got "+br::kMeshLengthsNames[size_t(got)]+")");
        };
        using S=mm::integ::PoseSnapshot;
        with([&](S& s,int64_t&){s.bodyType=kBodyMan;},Q::Body,"the man's body");
        with([&](S& s,int64_t&){s.bodyType=-1;},Q::Body,"unknown body");
        with([&](S& s,int64_t&){s.weight=0;},Q::Motion,"weight 0");
        with([&](S& s,int64_t& now){s.publishTicks=now-2*g_maxAge;},Q::Motion,"stale pose");
        with([&](S& s,int64_t&){++s.rig;},Q::NotArmed,"another rig");
        with([&](S&,int64_t& now){g_hot.perspectiveWrite.Publish(false,now);},Q::Perspective,"first person");
        with([&](S&,int64_t&){g_hot.mmActive.store(false);},Q::Motion,"motion inactive");g_hot.mmActive.store(true);
        with([&](S&,int64_t&){g_hot.fault.store(true);},Q::Off,"fault");g_hot.fault.store(false);
        with([&](S&,int64_t&){g_hot.armed.store(false);},Q::NotArmed,"disarmed");g_hot.armed.store(true);
        ragdoll::g_episode.Begin(0.0);ragdoll::g_episode.Tick(true,0.1);
        with([&](S&,int64_t&){},Q::Ragdoll,"ragdoll");
        ragdoll::g_episode.Abort(5.0);
        check(query()==Q::Ready,L+"query: ready again");
        // the helpers of a call are not written: refused until a call writes them again
        int64_t now=Publish(R,true,R.bodyType,1.f,-1);bones=rigPose;
        Call(R,bones,R.count,ReceiptAt(now,false),now);
        check(query()==Q::HelpersNotWritten,L+"query: the previous call was refused");
        published(rigPose);br::NoteNotEvaluated(cw::kPlayerCall);
        check(query()==Q::HelpersNotWritten,L+"query: the previous call never reached the recompute");
        published(rigPose);now=Publish(R,true,R.bodyType,1.f,-1);
        br::Evaluate(R.desc,reinterpret_cast<uint8_t*>(bones.data()),R.count,R.rig+1,ReceiptAt(now,true),now);
        check(query()==Q::Ready,L+"query: a call for another rig changes nothing");
        // the commit counts only while it is fresh, for this body, and until the next call of the armed rig
        with([&](S& s,int64_t& now){now+=2*g_maxAge;g_hot.perspectiveWrite.Publish(true,now);s.publishTicks=now;},Q::HelpersNotWritten,"the last commit is too old");
        const auto after=[&](bool tpp,int bodyType,const std::vector<float>& in)
        {
            published(rigPose);const int64_t at=Publish(R,tpp,bodyType,1.f,-1);bones=in;cw::Begin();
            return Call(R,bones,R.count,ReceiptAt(at,true),at);
        };
        check(!after(false,R.bodyType,rigPose)&&query()==Q::HelpersNotWritten,L+"query: the previous call was in first person");
        check(!after(true,-1,rigPose)&&query()==Q::HelpersNotWritten,L+"query: the previous call had no known body");
        std::vector<float> jump=rigPose,broken=rigPose;
        for(uint32_t i=0;i<R.count;++i)
        {
            if(R.names[i]==catalog[0])jump[size_t(i)*12]+=2.f;                       // the commit refuses a helper that would move by 2 m
            if(R.names[i]==mm::integ::CNameHash("LeftForeArm"))broken[size_t(i)*12+4]=std::nanf(""); // the graph can not be built
        }
        check(!after(true,R.bodyType,jump)&&bones==jump&&query()==Q::HelpersNotWritten,L+"query: the previous commit was refused");
        check(!after(true,R.bodyType,broken)&&query()==Q::HelpersNotWritten,L+"query: the previous graph could not be built");
        check(arm(Of(man),Of(R),mesh),L+"both bodies armed");
        check(after(true,man.bodyType,rigPose)&&query()==Q::HelpersNotWritten,L+"query: the previous commit was the man's");
        arm(kNone,Of(R),mesh);
    }

    // --- without the mark the constants are the rig's whatever the records hold: the same records as without the folder, bit for bit
    size_t hk=R.count;for(size_t i=0;i<R.count;++i)if(R.names[i]==catalog[0])hk=i;
    // what the engine hands over: helpers for the rig's lengths, one of them 1 cm off the graph, under core bones of either length
    std::vector<float> rest=plainRig;rest[hk*12]+=0.01f;const std::vector<float> longRest=posed(rest,1);
    const double engineError=worst(longRest,graphMesh);
    const uint32_t vt=cw::Bit(cw::kVehicleTransition),own=cw::Bit(cw::kBodyLengths);
    int64_t t=0;const auto rewind=[&]{LARGE_INTEGER q{};QueryPerformanceCounter(&q);t=q.QuadPart-20*g_hz;};rewind();
    // one call on a running clock. By default as in the game's own mounted pose: weight 0, motion inactive, the vehicle camera shows the body.
    struct Opt{bool published=false,vehicle=true,camera=false,snapshot=true;const mm::mappingcycle::Receipt* receipt=nullptr;int body=-2;uint64_t rig=0;int64_t age=0;bool moved=false;};
    auto zcall=[&](const std::vector<float>& in,uint32_t writers,double seconds,Opt o={})
    {
        t+=int64_t(seconds*double(g_hz));bones=in;cw::Begin();cw::MarkPlayerCall();
        for(uint32_t w=0;w<cw::kWriterCount;++w)if(writers&(1u<<w))cw::Mark(cw::Writer(w));
        if(o.published)cw::Mark(cw::kDriver);
        cw::MarkZeroWindow(o.vehicle&&!o.published);g_hot.mmActive.store(o.published);
        const bool allows=o.published||o.camera;
        PublishAt(R,allows,o.body==-2?R.bodyType:o.body,o.published?1.f:0.f,o.snapshot?t-1:t-2*g_maxAge,t);
        auto receipt=o.receipt?*o.receipt:ReceiptAt(t,true);receipt.startedTicks=receipt.lastTicks?t-20-o.age:0;receipt.lastTicks=receipt.lastTicks?t-10-o.age:0;
        if(!allows&&receipt.status==mm::mappingcycle::ConsumeStatus::Complete)receipt.status=mm::mappingcycle::ConsumeStatus::Denied;
        const uint64_t descriptor=g_hot.playerDesc.load();if(o.moved)g_hot.playerDesc.store(descriptor+0x100);
        const bool ok=br::Evaluate(R.desc,reinterpret_cast<uint8_t*>(bones.data()),R.count,o.rig?o.rig:R.rig,receipt,t);
        g_hot.playerDesc.store(descriptor);g_hot.mmActive.store(true);return ok;
    };
    auto drawn=[&](bool shown=true){return br::QueryDrawnLengths(R.rig,R.bodyType,shown,true,t);};
    mm::integ::SetKnownBody(R.bodyType);
    {
        const std::pair<const std::vector<float>*,uint32_t> calls[]={{&longRest,0u},{&longRest,vt},{&rest,0u},{&longRest,vt},{&longRest,0u},{&longRest,0u},{&rest,vt},{&rest,0u},{&longRest,0u}};
        std::vector<std::vector<float>> before;std::vector<bool> wrote;
        for(int with=0;with<2;++with)
        {
            rewind();check(arm(kNone,Of(R),with?mesh:kNone),L+"arm");
            check(published(meshPose,false)&&bones==plainMesh,L+"a published call without the mark: the constants of the rig's lengths");
            check(published(halfPose,false),L+"writes");size_t n=0;bool same=true;
            const auto next=[&](bool ok){if(!with){before.push_back(bones);wrote.push_back(ok);}else{same=same&&bones==before[n]&&ok==wrote[n];}++n;};
            next(true);for(const auto& c:calls)next(zcall(*c.first,c.second,.1));next(zcall(longRest,0,.5));
            check(same,L+"weight-0 calls without the mark on either length: the records without the folder, bit for bit");
        }
        check(before.back()==longRest&&before[1]!=graphMesh,L+"test setup: the last of these calls leaves the engine's records");
    }
    // --- with the mark, on poses the mod does not own
    check(engineError>0.02,L+"test setup: the engine's helpers are more than 2 cm off on the mesh's lengths");
    const double frame=1./60,fade=double(mm::helpercarry::kFadeSeconds);
    const double limit=0.003; // m, a helper relative to its parent between two calls
    using Q=br::MeshLengths;
    static_assert(br::kWriterRows==9&&std::string_view(cw::kWriterNames[cw::kBodyLengths])=="lengths","the mark has a coverage row of its own");
    auto fresh=[&]{rewind();arm(kNone,Of(R),mesh);};
    {
        fresh();check(drawn()==Q::HelpersNotWritten,L+"drawn lengths: no call since the arm");
        check(!zcall(longRest,vt,.1)&&drawn()==Q::HelpersNotWritten&&!zcall(longRest,vt,.1),L+"a weight-0 call without the mark does not open the answer");
        fresh();check(zcall(longRest,own,.1)&&bones==graphMesh,L+"nothing was on screen before: the graph of the lengths at once");
        fresh();check(zcall(rest,own,.1)&&bones==plainRig&&drawn()==Q::Ready,L+"one asking call at the rig's lengths: ready");
        check(query()==Q::Ready,L+"the call with the mark also counts for a published pose");
        fresh();check(zcall(rest,own,.1,{.snapshot=false})&&drawn()==Q::Ready,L+"a stale pose snapshot of the known body: written, ready");
        check(zcall(rest,own,.1,{.vehicle=false,.camera=true})&&drawn(false)==Q::Ready,L+"on foot by the camera's permission");
        check(zcall(rest,own,.1,{.published=true})&&drawn()==Q::Ready,L+"a published pose");
        fresh();check(zcall(rest,own,.1),L+"writes");
        check(!zcall(rest,own,.1,{.vehicle=false})&&bones==rest&&drawn()==Q::HelpersNotWritten,L+"no permission to write the third-person pose: nothing written");
        check(drawn(false)==Q::Perspective,L+"drawn lengths: first person");
        check(zcall(longRest,own,.1)&&bones==graphMesh,L+"back in third person: the graph at once");
    }
    for(const int body:{int(kBodyMan),-1})
    {
        mm::integ::SetKnownBody(R.bodyType);fresh();check(zcall(rest,own,.1),L+"writes");mm::integ::SetKnownBody(body);
        check(!zcall(rest,own,.1)&&bones==rest&&drawn()==Q::HelpersNotWritten,L+"the known body is not hers: nothing written, whatever the snapshot says");
        check(br::QueryDrawnLengths(R.rig,body,true,true,t)==Q::Body,L+"drawn lengths: a body without the bundle");
    }
    mm::integ::SetKnownBody(R.bodyType);
    // the body changes after the helpers were computed, before the commit
    for(const auto& c:{std::pair<uint32_t,bool>{own,false},{own,true},{0u,true}})
        for(const int body:{int(kBodyMan),-1})
        {
            fresh();check(zcall(rest,own,.1),L+"writes");const auto refused=br::ReadCounters().commitRejected;int readings=0;
            g_atClock=[&]
            {
                ++readings;
                if(c.second)PublishAt(R,true,body,1.f,t-1,t);else mm::integ::SetKnownBody(body);
            };
            const bool wrote=zcall(rest,c.first,.1,{.published=c.second});g_atClock=nullptr;
            char what[200];std::snprintf(what,sizeof what,"%sthe body changes to %d between the solve and the commit (%s%s): the commit is refused, nothing written",L.c_str(),body,
                                         c.second?"published pose":"the game's own pose",c.first?", with the mark":"");
            check(readings==1&&br::ReadCounters().commitRejected==refused+1&&!wrote&&bones==rest&&drawn()==Q::HelpersNotWritten,what);
            mm::integ::SetKnownBody(R.bodyType);check(zcall(rest,c.first,.1,{.published=c.second})&&bones!=rest,L+"and with her body again: writes");
        }
    {
        fresh();check(zcall(rest,own,.1),L+"writes");
        check(!zcall(rest,own,.1,{.rig=R.rig+1})&&bones==rest&&drawn()==Q::Ready,L+"a call for another rig: nothing written, nothing changed");
        check(br::QueryDrawnLengths(R.rig+1,R.bodyType,true,true,t)==Q::NotArmed,L+"drawn lengths: another rig");
        t+=2*g_maxAge;check(drawn()==Q::HelpersNotWritten,L+"drawn lengths: the last commit is too old");t-=2*g_maxAge;
        ragdoll::g_episode.Begin(0.0);ragdoll::g_episode.Tick(true,0.1);check(drawn()==Q::Ragdoll,L+"drawn lengths: ragdoll");
        check(!zcall(rest,own,.1)&&bones==rest,L+"ragdoll: nothing written");ragdoll::g_episode.Abort(5.0);
        g_hot.fault.store(true);check(drawn()==Q::Off,L+"drawn lengths: fault");g_hot.fault.store(false);
        br::SetZeroWriterRecompute(false);
        check(!zcall(rest,own,.1)&&bones==rest&&drawn()==Q::HelpersNotWritten,L+"weight-0 recompute switched off: refused with the mark too");
        br::SetZeroWriterRecompute(true);
        arm(Of(man),Of(R),kNone);check(drawn()==Q::NoBundle&&br::QueryDrawnLengths(R.rig,R.bodyType,true,false,t)==Q::HelpersNotWritten,L+"drawn lengths: the second bundle only where it is needed");
        mm::integ::SetKnownBody(kBodyMan);
        check(zcall(rest,own,.1,{.body=kBodyMan})&&br::QueryDrawnLengths(R.rig,kBodyMan,true,false,t)==Q::Ready&&br::QueryDrawnLengths(R.rig,R.bodyType,true,false,t)==Q::HelpersNotWritten,
              L+"drawn lengths: the man with his only bundle, and not the woman after his call");
        mm::integ::SetKnownBody(R.bodyType);
    }
    // --- coming from the engine's helpers, and giving a deviation up
    auto step=[&](std::vector<float>& last,double& most){most=std::fmax(most,worst(bones,last));last=bones;};
    for(const bool foot:{false,true})
    {
        const Opt o{.published=foot};
        fresh();check(zcall(longRest,0,.1)&&bones==longRest,L+"a call without the mark leaves the engine's records");
        std::vector<float> last=bones;double most=0;bool wrote=true;int calls=0;
        while(bones!=graphMesh&&calls<60){wrote=zcall(longRest,own,frame,o)&&wrote;step(last,most);++calls;}
        std::printf("%sfrom the engine's helpers (%.2f cm off) to the graph: %d calls at 60 per second, largest step %.3f cm\n",L.c_str(),100*engineError,calls,100*most);
        check(wrote&&most<limit&&std::abs(calls-int(fade/frame))<=2,L+"from the engine's helpers to the graph of the lengths in the fade time, no step");
        check(zcall(longRest,own,frame,o)&&bones==graphMesh,L+"and it stays there");
        // back to calls without the mark at weight 0: the engine's records again, no step
        most=0;calls=0;last=plainRig;check(zcall(rest,own,.1,o),L+"writes");last=bones;
        do{zcall(rest,0,frame);step(last,most);++calls;}while(bones!=rest&&calls<60);
        check(bones==rest&&most<limit,L+"the mark goes away at the rig's lengths: fades to the engine's records");
    }
    // --- the lower level of detail: a cycle without the helpers below the hands (both bundles: the catalog has them)
    {
        const auto armBoth=[&]{rewind();arm(Of(man),Of(R),mesh);};armBoth();
        const auto names=br::RequiredCatalog();
        std::vector<bool> hand(names.size());size_t hands=0;
        for(size_t i=0;i<names.size();++i)
        {
            const auto at=std::find(R.names.begin(),R.names.end(),names[i])-R.names.begin();
            for(int p=R.fx.parents[size_t(at)];p>=0;p=R.fx.parents[size_t(p)])
                if(R.names[size_t(p)]==mm::integ::CNameHash("LeftHand")||R.names[size_t(p)]==mm::integ::CNameHash("RightHand")){hand[i]=true;++hands;break;}
        }
        check(hands==28&&names.size()==106,L+"test setup: 28 of the 106 helpers are below a hand");
        // written / still native, one by one
        const auto cycle=[&](auto written,auto copied)
        {
            mm::mappingcycle::Receipt r=ReceiptAt(t,true);r.covered=r.equal=0;
            for(size_t i=0;i<names.size();++i)
            {
                if(written(i)){r.written[i/64]|=uint64_t{1}<<(i%64);++r.covered;}
                if(written(i)&&copied(i)){r.copied[i/64]|=uint64_t{1}<<(i%64);++r.equal;}
            }
            r.complete=r.covered==r.required&&r.equal==r.required;
            if(!r.complete)r.status=mm::mappingcycle::ConsumeStatus::Incomplete;
            return r;
        };
        const auto yes=[](size_t){return true;};
        const auto low=cycle([&](size_t i){return !hand[i];},yes);
        const auto denied=[&]{auto r=low;r.status=mm::mappingcycle::ConsumeStatus::Denied;return r;}();
        const size_t arm0=size_t(std::find(hand.begin(),hand.end(),false)-hand.begin()),hand0=size_t(std::find(hand.begin(),hand.end(),true)-hand.begin());
        const auto lacksOne=cycle([&](size_t i){return !hand[i]&&i!=arm0;},yes);
        const auto otherArm=cycle(yes,[&](size_t i){return i!=arm0;}),otherHand=cycle(yes,[&](size_t i){return i!=hand0;});
        for(const auto* r:{&low,&denied,&otherHand})
            for(const bool foot:{false,true})
            {
                if(foot&&r==&denied)continue;
                armBoth();check(zcall(longRest,own,.1,{.published=foot,.receipt=r})&&bones==graphMesh&&drawn()==Q::Ready,L+"a cycle that serves her helpers: written with the mark");
                armBoth();check(!zcall(longRest,vt,.1,{.published=foot,.receipt=r})&&bones==longRest,L+"the same cycle without the mark: refused as before");
            }
        for(const auto* r:{&lacksOne,&otherArm})
        {
            armBoth();check(!zcall(longRest,own,.1,{.receipt=r})&&bones==longRest&&drawn()==Q::HelpersNotWritten,L+"a helper above the hands is missing or changed: not served");
        }
        armBoth();check(!zcall(longRest,own,.1,{.vehicle=false,.camera=true,.receipt=&denied})&&bones==longRest,L+"a denied receipt away from the vehicle camera: refused");
        mm::integ::SetKnownBody(kBodyMan);
        armBoth();check(zcall(rest,own,.1,{.receipt=&low,.body=kBodyMan}),L+"the man's helpers: the cycle without the hands serves him");
        armBoth();check(!zcall(rest,own,.1,{.receipt=&otherHand,.body=kBodyMan})&&bones==rest,L+"the man's helpers: one below a hand was written with something else: refused");
        mm::integ::SetKnownBody(R.bodyType);
    }
    // --- calls whose receipt does not serve her: led to the engine's records, back from them, no step
    for(const bool foot:{false,true})
    {
        mm::mappingcycle::Receipt none;none.required=g_required;
        fresh();check(zcall(longRest,own,frame,{.published=foot})&&bones==graphMesh,L+"writes");
        std::vector<float> last=bones;double most=0;int until=0;bool answers=true;
        for(int i=1;i<=40;++i)
        {
            const bool ok=zcall(longRest,own,frame,{.published=foot,.receipt=&none});step(last,most);
            if(ok)until=i;else check(bones==longRest,L+"refused: the engine's records stay");
            if(i<=5)check(bones==graphMesh,L+"the first 0.1 s without a receipt change nothing");
            answers=answers&&drawn()==Q::HelpersNotWritten;
        }
        std::printf("%sno receipt for 40 calls: written %d calls, largest step %.3f cm\n",L.c_str(),until,100*most);
        check(std::abs(until-int((.1+fade)/frame))<=2&&most<limit,L+"no receipt: led to the engine's records in the fade time, no step");
        // the engine's own helper jumps while hers is refused: the way back starts where the helper was shown, not where it is now
        std::vector<float> other=longRest;other[hk*12]+=.015f;zcall(other,own,frame,{.published=foot});
        std::vector<float> back=bones;check(std::fabs(back[hk*12]-last[hk*12])<limit,L+"back from the engine's records: from the place shown before, no step");
        for(int i=0;i<12;++i)zcall(longRest,own,frame,{.published=foot,.receipt=&none});
        last=bones;
        check(answers,L+"no receipt: the answer is not ready from the first call on");
        int calls=0;while(bones!=graphMesh&&calls<60){zcall(longRest,own,frame,{.published=foot});step(last,most);answers=answers&&drawn()==Q::Ready;++calls;}
        check(answers&&most<limit&&std::abs(calls-int(fade/frame))<=2,L+"the receipt is back: ready at once, back to the graph in the fade time, no step");
        // one call without a receipt between served ones
        check(zcall(longRest,own,frame,{.published=foot,.receipt=&none})&&bones==graphMesh&&drawn()==Q::HelpersNotWritten,L+"a single call without a receipt: the graph is shown, the answer is not ready");
        check(zcall(longRest,own,frame,{.published=foot})&&bones==graphMesh&&drawn()==Q::Ready,L+"and the next served call: ready");
    }
    // --- a refused commit shows the engine's record for that call only
    {
        fresh();check(zcall(longRest,own,.1)&&bones==graphMesh,L+"writes");
        std::vector<float> jump=longRest;jump[hk*12]+=2.f;
        check(!zcall(jump,own,frame)&&bones==jump&&drawn()==Q::HelpersNotWritten,L+"with the mark: a helper that would move by 2 m is refused");
        std::vector<float> last=longRest;double most=0;int calls=0;
        while(bones!=graphMesh&&calls<60){zcall(longRest,own,frame);step(last,most);++calls;}
        check(most<limit&&std::abs(calls-int(fade/frame))<=2,L+"the way back starts at the engine's helpers of the refused call: the graph after the fade time, no step");
    }
    // --- what is on screen decides where the next call with the mark starts
    {
        namespace mc=mm::mappingcycle;
        const auto stepFrom=[&](const std::vector<float>& shown,const std::vector<float>& in,double seconds,Opt o={}){std::vector<float> last=shown;double most=0;const bool ok=zcall(in,own,seconds,o);step(last,most);return ok?most:1.0;};
        const auto startsThere=[&](double m,const char* what){char text[200];std::snprintf(text,sizeof text,"%sthe next call with the mark starts at the engine's helpers after %s (step %.2f cm)",L.c_str(),what,100*m);check(m<limit,text);};
        mc::Receipt none;none.required=g_required;
        std::vector<float> broken=longRest,jump=rest;jump[hk*12]+=2.f;
        for(uint32_t i=0;i<R.count;++i)if(R.names[i]==mm::integ::CNameHash("LeftForeArm"))broken[size_t(i)*12+4]=std::nanf("");
        // arming: the calls before it were the engine's
        const auto armUnseen=[&]{armOnly(kNone,Of(R),mesh);}; // nobody has seen a call since
        rewind();armUnseen();startsThere(stepFrom(longRest,longRest,1),"an arm");
        const auto graph=[&]{for(int i=0;i<30;++i)zcall(longRest,own,frame);check(bones==graphMesh,L+"test setup: the graph is shown");};
        graph();armUnseen();startsThere(stepFrom(longRest,longRest,.2),"an arm a while after the last call");
        zcall(rest,0,frame,{.vehicle=false});armUnseen();startsThere(stepFrom(longRest,longRest,.2),"an arm a while after a first-person call");
        graph();armUnseen();check(zcall(longRest,own,frame)&&bones==graphMesh,L+"armed again between two calls: the graph stays");
        // the player's own call from a new descriptor, before the next arm
        for(const int n:{1,12})
        {
            fresh();zcall(longRest,own,.1);check(bones==graphMesh&&drawn()==Q::Ready,L+"writes, ready");bool refused=true;
            for(int i=0;i<n;++i)refused=refused&&!zcall(longRest,own,frame,{.moved=true})&&bones==longRest&&drawn()==Q::HelpersNotWritten;
            check(refused,L+"the player's descriptor has moved: nothing written, and the answer says so from the first call on");
            startsThere(stepFrom(longRest,longRest,frame),"calls from a moved descriptor");
        }
        fresh();zcall(longRest,own,.1);br::NoteNotEvaluated(cw::kPlayerCall);startsThere(stepFrom(longRest,longRest,frame),"a call that did not reach the recompute");
        fresh();zcall(longRest,vt,frame);startsThere(stepFrom(longRest,longRest,frame),"a weight-0 writer's call without a reference");
        fresh();zcall(longRest,own,.1);zcall(broken,own,frame);startsThere(stepFrom(longRest,longRest,frame),"a graph that could not be built");
        fresh();zcall(longRest,own,.1);zcall(longRest,0,frame,{.published=true,.receipt=&none});startsThere(stepFrom(longRest,longRest,frame),"a refused call without the mark");
        fresh();zcall(rest,own,.1);zcall(jump,0,frame);startsThere(stepFrom(rest,rest,frame),"a refused call of the fade back");
        fresh();zcall(rest,own,.1);zcall(jump,0,frame,{.published=true});startsThere(stepFrom(rest,rest,frame),"a refused commit without the mark");
        fresh();zcall(longRest,own,.1);zcall(rest,own,frame,{.rig=R.rig+1});check(zcall(longRest,own,frame)&&bones==graphMesh,L+"a call for another rig does not change what is on screen");
        // the mark goes away, or comes back, while a fade is on its way
        const auto engine=[&]{fresh();zcall(rest,0,.1);};
        engine();for(int i=0;i<6;++i)zcall(rest,own,frame);
        {std::vector<float> last=bones;double most=0;zcall(rest,0,frame);step(last,most);check(most<limit,L+"the mark goes away on the way to the graph: no step");}
        fresh();for(int i=0;i<30;++i)zcall(rest,own,frame);zcall(rest,0,.2);
        {const std::vector<float> last=bones;check(stepFrom(last,rest,frame)<limit,L+"the mark comes back during the fade to the engine's helpers: no step");}
        for(int i=0;i<30;++i)zcall(rest,own,frame);zcall(rest,0,.5);zcall(rest,vt,frame);
        {const std::vector<float> last=bones;check(stepFrom(last,rest,frame)<limit,L+"the mark comes after a weight-0 writer's call: no step");}
        engine();zcall(rest,own,frame);for(int i=0;i<28;++i)zcall(rest,own,frame,{.receipt=&none});zcall(rest,0,frame,{.published=true});
        {const std::vector<float> last=bones;check(stepFrom(last,rest,frame,{.receipt=&none})<limit,L+"no receipt after a published call: a whole fade, no step");}
        // the same with the weight-0 recompute switched off: a published call shows the graph there too
        engine();br::SetZeroWriterRecompute(false);
        for(int i=0;i<3;++i)zcall(rest,own,frame,{.published=true});
        for(int i=0;i<3;++i)zcall(rest,0,frame,{.published=true});
        {const std::vector<float> last=bones;check(last==plainRig&&stepFrom(last,rest,frame,{.published=true})<limit,L+"the mark comes back with the weight-0 recompute switched off: no step");}
        br::SetZeroWriterRecompute(true);
        fresh();zcall(rest,own,.1);zcall(jump,own,frame);zcall(rest,own,frame,{.receipt=&none});
        check(zcall(rest,0,frame)&&bones==rest,L+"the mark goes away while the engine's helpers are on screen: they stay");
        // counted: commit when served, fade while kept or led away, receipt after that
        const auto row=[](br::Outcome o){return br::ReadCoverage().byWriter[cw::kBodyLengths][size_t(o)];};
        fresh();const auto commits=row(br::Outcome::Committed),fading=row(br::Outcome::Fade),refusals=row(br::Outcome::Receipt);
        zcall(longRest,own,frame);for(int i=0;i<40;++i)zcall(longRest,own,frame,{.receipt=&none});
        const auto fades=row(br::Outcome::Fade)-fading,refused=row(br::Outcome::Receipt)-refusals;
        check(row(br::Outcome::Committed)==commits+1&&fades>=28&&fades<=32&&fades+refused==40,L+"coverage: one commit, the unserved calls as fade, then as receipt");
        // a receipt of another moment or another catalog does not serve
        auto otherCatalog=ReceiptAt(t,true);--otherCatalog.required;
        fresh();check(!zcall(longRest,own,frame,{.age=2*g_maxAge})&&bones==longRest,L+"an old receipt does not serve");
        fresh();zcall(longRest,own,.1);check(zcall(longRest,own,frame,{.age=2*g_maxAge})&&bones==graphMesh&&drawn()==Q::HelpersNotWritten,L+"an old receipt after a served call: kept for a moment like no receipt");
        fresh();check(!zcall(longRest,own,frame,{.receipt=&otherCatalog})&&bones==longRest,L+"a receipt for another catalog does not serve");
        fresh();t+=10*g_hz;check(!zcall(longRest,own,frame,{.age=g_maxAge-5*g_hz})&&bones==longRest,L+"a receipt that is too old at the commit: refused");
        // a deviation measured too long ago, or for the other body, is not used
        fresh();{LARGE_INTEGER q{};QueryPerformanceCounter(&q);t=q.QuadPart-g_maxAge-5*g_hz;zcall(rest,0,0);t=q.QuadPart-g_hz;check(!zcall(rest,vt,0)&&bones==rest,L+"an old deviation is not carried");}
        check(man.owned!=R.owned,L+"the bundles of the two bodies differ in the number of helpers: a deviation of one never fits the other");
        rewind();arm(Of(man),Of(R),mesh);zcall(rest,0,.1);zcall(rest,own,frame);
        mm::integ::SetKnownBody(kBodyMan);check(zcall(rest,own,frame,{.body=kBodyMan}),L+"writes");const std::vector<float> afterHer=bones;
        rewind();arm(Of(man),Of(R),mesh);zcall(rest,own,frame);
        check(zcall(rest,own,frame,{.body=kBodyMan})&&bones==afterHer,L+"her deviation is not used for him");mm::integ::SetKnownBody(R.bodyType);
        // the answers
        fresh();zcall(rest,own,.1);g_hot.armed.store(false);check(drawn()==Q::NotArmed,L+"drawn lengths: disarmed");g_hot.armed.store(true);
        arm(kNone,Of(R),mesh,"PROBE\n");check(drawn()==Q::Off,L+"drawn lengths: PROBE");zcall(rest,0,.1);
        check(!zcall(rest,own,.1,{.receipt=&none})&&bones==rest,L+"PROBE with the mark and no receipt: refused");
        // a catalog longer than the list of a receipt: only a complete cycle serves
        {
            g_hot.armed.store(false);Install(work,"APPLY\n",kNone,Of(R),mesh);br::Load(work.wstring());
            std::vector<uint64_t> longer;for(const uint64_t h:R.names)if(longer.size()<200&&std::find(catalog.begin(),catalog.end(),h)==catalog.end())longer.push_back(h);
            longer.insert(longer.end(),catalog.begin(),catalog.end());bones=R.original;rewind();
            check(br::PrepareArm(R.rig,R.fx.parents,R.names,longer),L+"test setup: a catalog of more than 256 bones");g_required=uint32_t(longer.size());g_hot.armed.store(true);
            auto part=ReceiptAt(t,true);part.complete=false;part.status=mc::ConsumeStatus::Incomplete;part.written.fill(~uint64_t{0});part.copied=part.written;part.equal=part.covered=g_required-1;
            check(!zcall(rest,own,.1,{.receipt=&part})&&bones==rest,L+"a helper the receipt can not name: not served");
        }
    }
    // --- the arms and the trunk have a share each: the game's exit clip has the rig's clavicles under arms of the mesh's lengths
    {
        namespace bf=mm::bodyfigure;
        const auto with=[&](std::vector<float> in,const std::vector<float>& from,std::initializer_list<const char*> names)
        { for(const char* n:names)for(uint32_t i=0;i<R.count;++i)if(R.names[i]==mm::integ::CNameHash(n))std::copy_n(&from[size_t(i)*12],3,&in[size_t(i)*12]);return in; };
        const auto clavicles=[&](std::vector<float> in,double longerBy)
        {
            for(const char* n:{"LeftArm","RightArm"})for(uint32_t i=0;i<R.count;++i)if(R.names[i]==mm::integ::CNameHash(n))
            {float* a=&in[size_t(i)*12];const double l=std::sqrt(double(a[0])*a[0]+double(a[1])*a[1]+double(a[2])*a[2]);for(int k=0;k<3;++k)a[k]=float(a[k]*(1+longerBy/l));}
            return in;
        };
        const auto marked=[&](const std::vector<float>& in){check(published(in),L+"writes");return bones;};
        const auto unmarked=[&](const std::vector<float>& in){check(published(in,false),L+"writes");return bones;};
        // largest distance of the helpers of a group, by the bone they hang on
        const auto apart=[&](const std::vector<float>& a,const std::vector<float>& b,std::initializer_list<const char*> parents)
        {
            double m=0;for(uint32_t i=0;i<R.count;++i)for(const char* p:parents)
                if(R.fx.parents[i]>=0&&R.names[size_t(R.fx.parents[i])]==mm::integ::CNameHash(p))m=std::fmax(m,Dist(&a[size_t(i)*12],&b[size_t(i)*12]));
            return m;
        };
        const auto chest={"Spine3","LeftShoulder","RightShoulder"},below={"LeftForeArm","RightForeArm"};
        arm(kNone,Of(R),mesh);
        const std::vector<float> exitClip=with(rigPose,meshPose,{"LeftForeArm","RightForeArm","LeftHand","RightHand"});
        const auto shown=marked(exitClip),byRig=unmarked(exitClip);
        std::printf("%sarms at the mesh's lengths under a trunk of the rig: trunk helpers %.1e m from the first bundle, forearm helpers %.1e m from the second (the bundles there: %.2f and %.2f cm apart)\n",L.c_str(),
                    apart(shown,byRig,chest),apart(shown,graphMesh,below),100*apart(graphMesh,plainMesh,chest),100*apart(byRig,graphMesh,below));
        check(apart(shown,byRig,chest)<2e-5&&apart(graphMesh,plainMesh,chest)>.005,L+"the trunk's helpers follow the clavicles");
        check(apart(shown,graphMesh,below)<2e-5&&apart(byRig,graphMesh,below)>.005,L+"the forearm's helpers follow the arms");
        const std::vector<float> narrow=clavicles(rigPose,-.015);
        check(marked(narrow)==unmarked(narrow),L+"clavicles that are only narrower: the constants of the rig's lengths, bit for bit");
        // the shoulder slider lengthens her clavicles without a step back to the rig's constants
        const auto stage=[&](float trunk,float cm,int body){bf::Shares s;s.arm=1;s.trunk=trunk;s.shoulderCm=cm;s.body=body;bf::g_shares.Publish(s);bf::g_active.store(true);};
        const std::vector<float> wide=clavicles(meshPose,.04/2/.91);
        const auto plain=marked(wide);
        stage(1,5,0);const auto whole=marked(wide); // further than the clavicles are: the whole of the mesh's constants
        stage(1,4,0);const auto four=marked(wide);
        std::printf("%sclavicles 2.2 cm longer by the slider: helpers up to %.2f cm apart with and without its part\n",L.c_str(),100*worst(four,plain));
        check(four==whole&&worst(four,plain)>.003,L+"the shoulder slider at +4 cm: her own constants");
        check(unmarked(wide)!=four&&marked(meshPose)==graphMesh,L+"and nothing else changes with it");
        stage(1,4,1);check(marked(wide)==plain,L+"the slider of the other body is not taken off");
        stage(1,4,0);bf::g_active.store(false);check(marked(wide)==plain,L+"nor one that is not at work");
        // the trunk alone (arms that need the rig's lengths)
        const std::vector<float> trunkOnly=with(meshPose,rigPose,{"LeftForeArm","RightForeArm","LeftHand","RightHand"});
        check(marked(trunkOnly)==unmarked(trunkOnly),L+"the clavicles alone say nothing without the stage that sets the lengths");
        stage(1,0,0);const auto alone=marked(trunkOnly);check(apart(alone,unmarked(trunkOnly),chest)>.005&&apart(alone,unmarked(trunkOnly),below)<2e-5,L+"with it the trunk has her constants and the arms the rig's");
        bf::g_active.store(false);bf::g_shares.Publish({});
    }
    // --- a rig that leaves helpers to the engine keeps the rig's lengths; the flag for the other stages
    {
        auto& flag=mm::bodyfigure::g_meshReady;
        check(arm(kNone,Of(R),mesh)&&flag.load(),L+"flag: set by the arm");
        g_hot.armed.store(false);br::OnDisarmed();check(!flag.load(),L+"flag: cleared when the rig is given up");
        std::vector<uint64_t> launcher(R.names);std::vector<int16_t> parents(R.fx.parents);
        check(LauncherRig(launcher,parents),L+"test setup: launcher rig");
        check(br::PrepareArm(R.rig,R.fx.parents,R.names,catalog)&&flag.load(),L+"flag: set again");
        check(br::PrepareArm(R.rig,parents,launcher,catalog)&&!br::MeshLengthsArmed()&&!flag.load(),L+"launcher rig: armed, her own lengths are not offered");
        g_hot.armed.store(true);check(drawn()==Q::NoBundle&&query()==Q::NoBundle,L+"launcher rig: the answers say so");
        check(arm(kNone,Of(R),mesh)&&flag.load(),L+"flag: set by the base rig");
        g_hot.armed.store(false);check(!br::PrepareArm(R.rig,{R.fx.parents.data(),294},{R.names.data(),294},catalog)&&!flag.load(),L+"flag: cleared by a refused arm");
        check(arm(kNone,Of(R),kNone)&&!flag.load(),L+"flag: not set without the bundle");
        check(arm(kNone,Of(R),mesh)&&flag.load(),L+"flag: set");br::Disable();check(!flag.load(),L+"flag: cleared by Disable");
        check(arm(kNone,Of(R),mesh)&&flag.load(),L+"flag: set");g_hot.armed.store(false);
        Install(work,"OFF\n",kNone,Of(R),mesh);check(br::Load(work.wstring())&&!flag.load(),L+"flag: cleared by a new load");
    }
    mm::integ::SetKnownBody(-1);
    bones=R.original;g_hot.armed.store(false);
}
} // namespace

int main(int argc,char** argv)
{
    if(argc<4){std::printf("usage: BodyHelperRuntimeTest <man fixture dir> <woman fixture dir> <woman mesh-length bundle dir>\n");return 2;}
    LARGE_INTEGER hz{};QueryPerformanceFrequency(&hz);g_hz=hz.QuadPart;g_maxAge=hz.QuadPart*30;
    Body man,woman;
    check(Init(man,"man","man",kBodyMan,argv[1]),"man fixture loads");
    check(Init(woman,"woman","woman",kBodyWoman,argv[2]),"woman fixture loads");
    if(g_failures)return 1;
    check(man.count==619&&woman.count==645,"fixtures are the recorded merged rigs (man 619 bones, woman 645 bones: the 619-bone base plus 26 hair bones)");
    const fs::path root=fs::temp_directory_path()/("utpp_helper_runtime_test_"+std::to_string(GetCurrentProcessId()));
    fs::create_directories(root/"man");fs::create_directories(root/"woman");fs::create_directories(root/"both");
    Suite(man,woman,root/"man");
    Suite(woman,man,root/"woman");
    Cross(man,woman,root/"both");
    HostPublished(man,woman,root/"both");
    ZeroWeightWriters(man,woman,root/"both");
    MeshLengths(man,woman,argv[3],root/"both");
    std::error_code ec;fs::remove_all(root,ec);
    std::printf("%d checks, %d failures\n",g_checks,g_failures);
    return g_failures?1:0;
}
