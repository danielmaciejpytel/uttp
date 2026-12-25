// Pure admission and hot-gate rules of the helper recompute path (mm/BodyHelperAdmission.hpp): what may write, for which body.
#include "../src/mm/BodyHelperAdmission.hpp"
#include "../src/mm/BodyHelperCarry.hpp"
#include "../src/mm/GameIntegration.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <string>
#include <vector>

namespace a=utpp::mm::helperadmission;

int main()
{
    int checks=0,failures=0;
    auto check=[&](bool ok,const char* label){++checks;if(!ok){++failures;std::printf("FAIL %s\n",label);}};
    static_assert(a::kApproved.size()==3,"one approved bundle per body and one more for the woman's mesh bone lengths");
    const auto& man=a::kApproved[0];
    const auto& woman=a::kApproved[1];
    const auto& mesh=a::kApproved[2];
    const std::string manProgram(man.programSha256),manBinding(man.bindingSha256);
    const std::string womanBundleProgram(woman.programSha256),womanBundleBinding(woman.bindingSha256);
    // first (woman-rig, NPC-derived) candidate bundle: hashes of its exact program.ir / binding.dat files
    const std::string womanProgram="d71653b7baa7d1dd623513e41bb16afb305c096834c38e82c6b6a7edb9e7469d";
    const std::string womanBinding="0b0a9d43843cd3f5fb39072c00f272241efcc50c8346a0da63497d345893a609";

    // --- admission
    {
        const auto v=a::Admit(a::Mode::Apply,manProgram,manBinding,man.owned,man.children);
        check(v.decision==a::Decision::LoadApply&&v.approved&&v.body==a::kBodyMan,"exact approved man bundle is admitted for APPLY, body man");
        const auto w=a::Admit(a::Mode::Apply,womanBundleProgram,womanBundleBinding,woman.owned,woman.children);
        check(w.decision==a::Decision::LoadApply&&w.approved&&w.body==a::kBodyWoman,"exact approved woman bundle is admitted for APPLY, body woman");
        const auto wprobe=a::Admit(a::Mode::Probe,womanBundleProgram,womanBundleBinding,woman.owned,woman.children);
        check(wprobe.decision==a::Decision::LoadProbe&&wprobe.approved&&wprobe.body==a::kBodyWoman,"PROBE of the approved woman bundle loads and is marked approved");
        check(man.programSha256!=woman.programSha256&&man.bindingSha256!=woman.bindingSha256&&man.body!=woman.body,"the two entries are different bundles for different bodies");
        const auto probe=a::Admit(a::Mode::Probe,manProgram,manBinding,man.owned,man.children);
        check(probe.decision==a::Decision::LoadProbe&&probe.approved,"PROBE of the approved bundle loads and is marked approved");
        check(a::Admit(a::Mode::Off,"","",0,0).decision==a::Decision::LoadOff,"OFF needs no bundle");
        // the woman's bundle for the bone lengths of her mesh: same body, same bones, its own variant
        const auto m=a::Admit(a::Mode::Apply,mesh.programSha256,mesh.bindingSha256,mesh.owned,mesh.children);
        check(m.decision==a::Decision::LoadApply&&m.approved&&m.body==a::kBodyWoman&&m.variant==a::Variant::MeshLengths,"mesh-length woman bundle is admitted for APPLY under its own variant");
        check(v.variant==a::Variant::RigLengths&&w.variant==a::Variant::RigLengths,"the man and the woman bundle are the rig-length variant");
        check(mesh.owned==woman.owned&&mesh.children==woman.children&&mesh.baseMinBones==woman.baseMinBones&&mesh.closureBones==woman.closureBones&&
              mesh.closureFingerprint==woman.closureFingerprint,"both woman bundles write the same number of helpers on the same rig layout");
        check(a::Admit(a::Mode::Apply,mesh.programSha256,woman.bindingSha256,76,0).decision==a::Decision::RefuseApply&&
              a::Admit(a::Mode::Apply,woman.programSha256,mesh.bindingSha256,76,0).decision==a::Decision::RefuseApply,"program and binding of different variants: APPLY refused");
    }
    // --- negative controls: the old NPC bundle and any modified bundle never write
    {
        const auto w=a::Admit(a::Mode::Apply,womanProgram,womanBinding,33,2);
        check(w.decision==a::Decision::RefuseApply&&!w.approved,"old NPC-derived woman candidate: APPLY refused (not an approved bundle)");
        const auto wp=a::Admit(a::Mode::Probe,womanProgram,womanBinding,33,2);
        check(wp.decision==a::Decision::LoadProbe&&!wp.approved&&wp.body==a::kBodyNone,"old NPC-derived woman candidate: PROBE loads as before, approves nothing");
        std::string changed=manProgram;changed[10]=changed[10]=='0'?'1':'0';
        check(a::Admit(a::Mode::Apply,changed,manBinding,man.owned,man.children).decision==a::Decision::RefuseApply,"modified program bytes: APPLY refused");
        changed=manBinding;changed[0]=changed[0]=='0'?'1':'0';
        check(a::Admit(a::Mode::Apply,manProgram,changed,man.owned,man.children).decision==a::Decision::RefuseApply,"modified binding bytes: APPLY refused");
        check(a::Admit(a::Mode::Apply,manProgram,manBinding,man.owned+1,man.children).decision==a::Decision::RefuseApply,"changed owned count: APPLY refused");
        check(a::Admit(a::Mode::Apply,manProgram,manBinding,man.owned,man.children+1).decision==a::Decision::RefuseApply,"changed child count: APPLY refused");
        check(a::Admit(a::Mode::Apply,manBinding,manProgram,man.owned,man.children).decision==a::Decision::RefuseApply,"swapped file hashes: APPLY refused");
        check(a::Admit(a::Mode::Apply,"","",man.owned,man.children).decision==a::Decision::RefuseApply,"empty hashes: APPLY refused");
        const std::array<a::Approved,1> emptyTable{{{a::kBodyMan,"","",78,0,619,151,0x75142735bc53fb92ull}}};
        check(a::Admit(a::Mode::Apply,"","",78,0,emptyTable).decision==a::Decision::RefuseApply,"table entry without a hash approves nothing");
        // bundles of the two bodies are not interchangeable: another body's program with this binding (and the reverse) is refused
        check(a::Admit(a::Mode::Apply,womanBundleProgram,manBinding,106,0).decision==a::Decision::RefuseApply,"woman program + man binding: APPLY refused");
        check(a::Admit(a::Mode::Apply,manProgram,womanBundleBinding,76,0).decision==a::Decision::RefuseApply,"man program + woman binding: APPLY refused");
        const auto wm=a::Admit(a::Mode::Apply,manProgram,manBinding,106,0);
        check(wm.body==a::kBodyMan&&!a::BodyMatches(wm.approved,wm.body,a::kBodyWoman),"man bundle is never accepted for the woman body");
        const auto ww=a::Admit(a::Mode::Apply,womanBundleProgram,womanBundleBinding,76,0);
        check(ww.body==a::kBodyWoman&&!a::BodyMatches(ww.approved,ww.body,a::kBodyMan),"woman bundle is never accepted for the man body");
        // the compiled-in table has exactly one entry per body and variant
        int men=0,women=0,womenMesh=0,other=0;
        for(const auto& e:a::kApproved)
        {
            const bool rig=e.variant==a::Variant::RigLengths;
            if(e.body==a::kBodyMan&&rig)++men;else if(e.body==a::kBodyWoman&&rig)++women;else if(e.body==a::kBodyWoman)++womenMesh;else ++other;
        }
        check(men==1&&women==1&&womenMesh==1&&other==0,"the compiled-in table has exactly one man, one woman and one mesh-length woman entry");
    }
    // --- rig signature: an approved bundle is valid for a rig that has the base and the bundle's bones in the approved layout
    {
        // synthetic rig: bone i has name hash 1000+i and parent i-1 (a chain); the bundle reads/writes bone 1003 (and so its ancestors 1000..1002)
        auto makeRig=[](uint32_t n,std::vector<uint64_t>& names,std::vector<int16_t>& parents)
        { names.resize(n);parents.resize(n);for(uint32_t i=0;i<n;++i){names[i]=1000u+i;parents[i]=int16_t(i?int(i)-1:-1);} };
        std::vector<uint64_t> names;std::vector<int16_t> parents;makeRig(8,names,parents);
        const std::vector<uint64_t> roots{1003};
        const auto sig=a::ComputeRigSignature<int16_t>(names,parents,roots);
        check(sig.ok&&sig.bones==4&&sig.fingerprint!=0,"signature of the chain 1000..1003: 4 bones");
        std::vector<int32_t> parents32(parents.begin(),parents.end());
        check(a::ComputeRigSignature<int32_t>(names,parents32,roots).fingerprint==sig.fingerprint,"signature is the same for int16 and int32 parent storage");
        a::Verdict v;v.approved=true;v.body=a::kBodyMan;v.baseMinBones=8;v.closureBones=sig.bones;v.closureFingerprint=sig.fingerprint;
        auto admits=[&](const a::Verdict& verdict,const std::vector<uint64_t>& n,const std::vector<int16_t>& p)
        { return a::CheckRig<int16_t>(verdict,n,p,roots); };
        check(admits(v,names,parents)==a::RigCheck::Ok,"approved bundle: the exact rig is admitted");
        // equipment / customisation: extra bones anywhere, in any order, never matter
        auto hairNames=names;auto hairParents=parents;
        for(uint32_t i=0;i<26;++i){hairNames.push_back(5000u+i);hairParents.push_back(int16_t(i<7?1:int(hairNames.size())-8));}
        check(admits(v,hairNames,hairParents)==a::RigCheck::Ok,"approved bundle: 26 extra hair-like bones are admitted");
        auto reversedNames=hairNames;std::reverse(reversedNames.begin(),reversedNames.end());
        std::vector<int16_t> reversedParents(hairParents.size());
        {const int32_t last=int32_t(hairParents.size())-1;for(int32_t i=0;i<=last;++i){const int32_t p=hairParents[last-i];reversedParents[i]=int16_t(p<0?-1:last-p);}}
        check(admits(v,reversedNames,reversedParents)==a::RigCheck::Ok,"approved bundle: the same rig in another bone order is admitted (index independent)");
        auto otherLeaf=hairParents;otherLeaf[hairParents.size()-1]=2;
        check(admits(v,hairNames,otherLeaf)==a::RigCheck::Ok,"approved bundle: another parent of a bone outside the bundle is admitted");
        // the bundle's own bones (and their ancestors) must keep the approved layout
        auto reparented=parents;reparented[3]=0;
        check(admits(v,names,reparented)==a::RigCheck::SignatureMismatch,"approved bundle: another parent of a bundle bone is refused");
        auto reparentedAncestor=parents;reparentedAncestor[1]=-1;
        check(admits(v,names,reparentedAncestor)==a::RigCheck::SignatureMismatch,"approved bundle: another parent of an ancestor of a bundle bone is refused");
        auto renamed=names;renamed[3]=9999;
        check(admits(v,renamed,parents)==a::RigCheck::SignatureMismatch,"approved bundle: a bundle bone missing from the rig is refused");
        auto duplicated=names;duplicated[6]=names[2];
        check(admits(v,duplicated,parents)==a::RigCheck::SignatureMismatch,"approved bundle: duplicate bone names are refused");
        auto outOfRange=parents;outOfRange[2]=int16_t(names.size());
        check(admits(v,names,outOfRange)==a::RigCheck::SignatureMismatch,"approved bundle: a parent index outside the rig is refused");
        // the base: fewer bones than the approved minimum (the 294-bone loading rig) is refused even if it has the bundle's bones
        a::Verdict base=v;base.baseMinBones=10;
        check(admits(base,names,parents)==a::RigCheck::TooFewBones,"approved bundle: fewer bones than the approved base are refused");
        check(admits(base,hairNames,hairParents)==a::RigCheck::Ok,"approved bundle: base plus extras is admitted");
        check(a::CheckRig<int16_t>(v,names,std::span<const int16_t>(parents.data(),4),roots)==a::RigCheck::TooFewBones,"approved bundle: names/parents length mismatch is refused");
        a::Verdict zeroBase=v;zeroBase.baseMinBones=0;
        check(admits(zeroBase,names,parents)!=a::RigCheck::Ok,"approved entry with base 0 accepts no rig");
        a::Verdict zeroCount=v;zeroCount.closureBones=0;
        check(admits(zeroCount,names,parents)!=a::RigCheck::Ok,"approved entry with closure size 0 accepts no rig");
        a::Verdict zeroFp=v;zeroFp.closureFingerprint=0;
        check(admits(zeroFp,names,parents)!=a::RigCheck::Ok,"approved entry with fingerprint 0 accepts no rig");
        a::Verdict unapproved;
        check(admits(unapproved,hairNames,hairParents)==a::RigCheck::Ok,"unapproved (PROBE-only) bundle: no rig restriction, it never writes");
        // the table: both bodies need the 619-bone base; the man bundle reads and writes a 179-bone closure, the woman bundle a 149-bone one
        // (the same bones minus the two right lower-leg helpers and the hand helpers); the rig does not tell the bodies apart - the live pose snapshot does (BodyMatches, every call)
        check(man.baseMinBones==619&&man.closureBones==179&&man.closureFingerprint!=0,"man entry: 619-bone base, 179-bone closure");
        check(woman.baseMinBones==619&&woman.closureBones==149&&woman.closureFingerprint!=0&&woman.closureFingerprint!=man.closureFingerprint,"woman entry: same base, its own 149-bone closure");
        const auto manVerdict=a::Admit(a::Mode::Apply,manProgram,manBinding,man.owned,man.children);
        std::vector<uint64_t> loadingNames;std::vector<int16_t> loadingParents;makeRig(294,loadingNames,loadingParents);
        check(a::CheckRig<int16_t>(manVerdict,loadingNames,loadingParents,roots)==a::RigCheck::TooFewBones,"294-bone loading rig is smaller than the approved base");

        // further layouts (arm cyberware): a group bone 2000 between bundle bone 1003 and its parent 1002
        auto grouped=names;auto groupedParents=parents;grouped.push_back(2000);groupedParents.push_back(2);groupedParents[3]=int16_t(grouped.size()-1);
        const auto gsig=a::ComputeRigSignature<int16_t>(grouped,groupedParents,roots);
        a::Layout layout{a::kBodyMan,"test group",gsig.bones,gsig.fingerprint,1,{}};layout.regroup[0]={1003,2000,true};
        const std::array<a::Layout,1> layouts{{layout}};
        const a::Layout* inForce=&layout;
        check(a::CheckRig<int16_t>(v,names,parents,roots,nullptr,&inForce,layouts)==a::RigCheck::Ok&&!inForce,"base rig: base layout in force");
        check(a::CheckRig<int16_t>(v,grouped,groupedParents,roots,nullptr,&inForce,layouts)==a::RigCheck::Ok&&inForce==&layouts[0],
              "regrouped rig: accepted with the matching layout of the same body");
        check(a::CheckRig<int16_t>(v,grouped,groupedParents,roots,nullptr,&inForce)==a::RigCheck::SignatureMismatch&&!inForce,
              "regrouped rig: refused when no layout of the table matches");
        a::Verdict other=v;other.body=a::kBodyWoman;
        check(a::CheckRig<int16_t>(other,grouped,groupedParents,roots,nullptr,&inForce,layouts)==a::RigCheck::SignatureMismatch,"layout of another body: refused");
        auto twice=grouped;auto twiceParents=groupedParents;twice.push_back(2001);twiceParents.push_back(1);twiceParents[2]=int16_t(twice.size()-1);
        check(a::CheckRig<int16_t>(v,twice,twiceParents,roots,nullptr,&inForce,layouts)==a::RigCheck::SignatureMismatch,"one more regrouped bundle bone: refused");
        std::array<std::pair<uint64_t,uint64_t>,a::kMaxRegroup> written{};std::array<uint64_t,a::kMaxRegroup> left{};uint32_t nw=0,nl=0;
        check(a::ResolveRegroup<int16_t>(layout,grouped,groupedParents,written,nw,left,nl)&&nw==1&&nl==0&&written[0].first==1003&&written[0].second==2000,
              "regroup resolves on the regrouped rig");
        check(!a::ResolveRegroup<int16_t>(layout,names,parents,written,nw,left,nl),"regroup does not resolve on the base rig");
        a::Layout leftLayout=layout;leftLayout.regroup[0].written=false;
        check(a::ResolveRegroup<int16_t>(leftLayout,grouped,groupedParents,written,nw,left,nl)&&nw==0&&nl==1&&left[0]==1003,"a helper left to the engine is reported as such");
        // the compiled-in layouts: one strong-arms and one launcher layout per body, distinct from the base closures
        check(a::NameHash("LeftForeArm")==0xAF6C21B281382FF0ull&&a::NameHash("LeftForeArm")==utpp::mm::integ::CNameHash("LeftForeArm"),"layout name hash = rig name hash");
        int strongArms=0,launchers=0;
        for(const auto& l:a::kRigLayouts)
        {
            check(l.closureBones&&l.closureFingerprint&&l.regroupCount<=a::kMaxRegroup&&l.closureFingerprint!=man.closureFingerprint&&
                  l.closureFingerprint!=woman.closureFingerprint,"compiled-in layout has a closure distinct from the base");
            if(l.label==std::string_view("strong arms"))++strongArms;
            if(l.label==std::string_view("projectile launcher"))++launchers;
        }
        check(strongArms==2&&launchers==2,"compiled-in layouts: strong arms and projectile launcher for each body");
    }
    // --- owner and body rules
    {
        check(a::OwnerAllows(true,false,false),"Mapping owner (experiment) keeps working for any bundle");
        check(a::OwnerAllows(false,true,true),"FK owner (shipped default) allowed for an approved bundle");
        check(!a::OwnerAllows(false,true,false),"FK owner NOT allowed for an unapproved bundle");
        check(!a::OwnerAllows(false,false,true),"no owner: not allowed");
        check(a::BodyMatches(true,a::kBodyMan,a::kBodyMan),"approved man bundle writes for the man body");
        check(a::BodyMatches(true,a::kBodyWoman,a::kBodyWoman),"approved woman bundle writes for the woman body");
        check(!a::BodyMatches(true,a::kBodyWoman,a::kBodyMan),"approved woman bundle never writes for the man body");
        check(!a::BodyMatches(true,a::kBodyWoman,a::kBodyNone),"approved woman bundle: unknown body (-1): no write");
        check(!a::BodyMatches(true,a::kBodyMan,a::kBodyWoman),"approved man bundle never writes for the woman body");
        check(!a::BodyMatches(true,a::kBodyMan,a::kBodyNone),"unknown body (-1): no write");
        check(a::BodyMatches(false,a::kBodyNone,a::kBodyWoman),"unapproved bundle keeps the legacy woman expectation (PROBE behaviour unchanged)");
        check(!a::BodyMatches(false,a::kBodyNone,a::kBodyMan),"unapproved bundle is never accepted for the man body");
    }
    // --- hot gate: every guard denies, in a fixed order
    {
        a::GateInputs ok;
        check(a::Gate(ok)==a::Reject::None,"all guards satisfied: no rejection");
        auto g=ok;g.ragdollGameOwned=true;
        check(a::Gate(g)==a::Reject::Ragdoll,"ragdoll episode (engine owns the pose): no write");
        g=ok;g.perspectiveOk=false;
        check(a::Gate(g)==a::Reject::Perspective,"first-person / stale perspective window: no write");
        g=ok;g.receiptComplete=false;
        check(a::Gate(g)==a::Reject::Receipt,"incomplete mapping-cycle receipt: no write");
        g=ok;g.fault=true;check(a::Gate(g)==a::Reject::Gate,"fault latched: no write");
        g=ok;g.enabled=false;check(a::Gate(g)==a::Reject::Gate,"disabled: no write");
        g=ok;g.ownerOk=false;check(a::Gate(g)==a::Reject::Gate,"owner not allowed: no write");
        g=ok;g.armed=false;check(a::Gate(g)==a::Reject::Gate,"disarmed: no write");
        g=ok;g.mmActive=false;check(a::Gate(g)==a::Reject::Gate,"motion matching inactive: no write");
        g=ok;g.identityOk=false;check(a::Gate(g)==a::Reject::Identity,"descriptor / rig / count identity mismatch: no write");
        // a missing plan also has no approved bundle, so ownerOk is false too: it must still be counted as identity, not gate
        g=ok;g.planPresent=false;g.ownerOk=false;g.identityOk=false;check(a::Gate(g)==a::Reject::Identity,"missing plan counts as identity, not gate");
        g=ok;g.planPresent=false;g.armed=false;check(a::Gate(g)==a::Reject::Gate,"disarmed beats a missing plan (the real gate reason wins)");
        g=ok;g.bodyOk=false;check(a::Gate(g)==a::Reject::Body,"wrong body: no write");
        g=ok;g.ragdollGameOwned=true;g.perspectiveOk=false;g.receiptComplete=false;g.bodyOk=false;
        check(a::Gate(g)==a::Reject::Ragdoll,"ragdoll wins over every other reason");
    }
    // --- host (v1) publishes carry the body the script reported (mm/GameIntegration.hpp SetKnownBody / StampHostIdentity)
    {
        namespace gi=utpp::mm::integ;
        gi::PoseSnapshot s;
        check(gi::KnownBody()==a::kBodyNone,"no body reported at start: unknown (-1)");
        gi::StampHostIdentity(s);
        check(s.bodyType==a::kBodyNone&&s.source==gi::kPoseSourceHost,"host publish before a body is reported: unknown body, host source");
        check(!a::BodyMatches(true,a::kBodyMan,s.bodyType)&&!a::BodyMatches(true,a::kBodyWoman,s.bodyType),"host publish, body not reported: no approved bundle admitted");
        gi::SetKnownBody(a::kBodyMan);gi::StampHostIdentity(s);
        check(a::BodyMatches(true,a::kBodyMan,s.bodyType)&&!a::BodyMatches(true,a::kBodyWoman,s.bodyType),"host publish, man reported: only the man bundle is admitted");
        gi::SetKnownBody(a::kBodyWoman);gi::StampHostIdentity(s);
        check(a::BodyMatches(true,a::kBodyWoman,s.bodyType)&&!a::BodyMatches(true,a::kBodyMan,s.bodyType),"host publish, body changed to woman: only the woman bundle is admitted");
        s.source=gi::kPoseSourceDriver;s.bodyType=a::kBodyMan;gi::StampHostIdentity(s);
        check(s.bodyType==a::kBodyWoman&&s.source==gi::kPoseSourceHost,"the stamp replaces the identity a reused snapshot kept from a driver pose");
        s.traceAction=2;s.traceOverlay=1;s.traceAiming=1;s.traceClip=7;s.reloadContactsEligible=s.reloadAuthoredClip=true;s.reloadContactsWeight=0.9f;
        gi::StampHostIdentity(s);
        check(s.traceAction==0&&s.traceAiming==0&&s.traceClip==-1&&!s.reloadContactsEligible&&!s.reloadAuthoredClip&&s.reloadContactsWeight==0.0f&&
              s.traceOverlay==1,"the stamp drops the weapon action and the reload correction of an earlier driver pose, the weapon overlay stays");
        gi::SetKnownBody(2);gi::StampHostIdentity(s);
        check(s.bodyType==a::kBodyNone&&!a::BodyMatches(true,a::kBodyMan,s.bodyType)&&!a::BodyMatches(true,a::kBodyWoman,s.bodyType),
              "an invalid reported body is unknown (-1): no bundle admitted");
        gi::SetKnownBody(a::kBodyNone);
    }
    // --- weight-0 writers: route of a call, the gate inputs of a zero route, the snapshot and reference rules
    {
        namespace cw=utpp::mm::corewrite;
        const uint32_t win=cw::kZeroWindow,veh=cw::kVehicleThirdPerson;
        const uint32_t vt=cw::Bit(cw::kVehicleTransition),vg=cw::Bit(cw::kVehicleGuards),nk=cw::Bit(cw::kNeckGuard),va=cw::Bit(cw::kVaultTorso);
        const uint32_t dr=cw::Bit(cw::kDriver),ho=cw::Bit(cw::kHost);
        for(const uint32_t w:{vt,vg,nk,va})
        {
            check(a::RouteOf(w|win,true)==a::Route::ZeroWritten,"a weight-0 writer inside its window: zero-written route");
            check(a::RouteOf(w|win,false)==a::Route::Published,"switch off: the weight-0 writer takes the published path");
            check(a::RouteOf(w,true)==a::Route::Published,"no window (FPP or no episode): the published path");
            check(a::RouteOf(w|dr|win,true)==a::Route::Published&&a::RouteOf(w|ho|win,true)==a::Route::Published,
                  "a published pose written in the same call: the published path (it recomputes from the final pose)");
        }
        check(a::RouteOf(win,true)==a::Route::ZeroReference&&a::RouteOf(win|veh,true)==a::Route::ZeroReference,"no writer inside the window: reference route");
        check(a::RouteOf(win,false)==a::Route::Published&&a::RouteOf(0,true)==a::Route::Published,"no window or switch off: published path");
        // the gate of a zero route: motion inactive is not a reason, the perspective passes by the camera permission or the vehicle camera
        a::GateInputs g;g.mmActive=false;
        a::ZeroRouteInputs(g,false,vt|win|veh);
        check(a::Gate(g)==a::Reject::None,"zero route, motion inactive, vehicle camera shows the third-person body: gate passes");
        g=a::GateInputs{};g.mmActive=false;a::ZeroRouteInputs(g,false,vt|win);
        check(a::Gate(g)==a::Reject::Perspective,"zero route without the vehicle third-person flag and without camera permission: perspective");
        g=a::GateInputs{};g.mmActive=false;a::ZeroRouteInputs(g,true,va|win);
        check(a::Gate(g)==a::Reject::None,"vault torso with the camera permission: gate passes");
        g=a::GateInputs{};g.mmActive=false;a::ZeroRouteInputs(g,true,vt|win|veh);g.armed=false;
        check(a::Gate(g)==a::Reject::Gate,"zero route keeps the other gate reasons (disarmed)");
        g=a::GateInputs{};g.mmActive=false;a::ZeroRouteInputs(g,true,vt|win|veh);g.receiptComplete=false;
        check(a::Gate(g)==a::Reject::Receipt,"zero route keeps the receipt requirement");
        g=a::GateInputs{};g.mmActive=false;
        check(a::Gate(g)==a::Reject::Gate,"published path with motion inactive: gate (unchanged)");
        // the snapshot: weight 0 is fine only on a zero route
        // calls with the mark of the body's own lengths: their receipt is judged helper by helper for the body
        namespace mc=utpp::mm::mappingcycle;
        check(a::OwnLengths(cw::Bit(cw::kBodyLengths)|cw::Bit(cw::kDriver))&&!a::OwnLengths(cw::Bit(cw::kDriver)|cw::Bit(cw::kRigLength)|cw::kZeroWindow),"only the length stage's bit is the mark");
        mc::HelperBits owned{},below{};owned[0]=0b0111;owned[3]=uint64_t{1}<<63;below[0]=0b0100;below[3]=0; // helper 2 hangs below a hand, helper 3 belongs to nobody
        mc::Receipt all;all.written=owned;all.copied=owned;
        check(a::ReceiptServes(all,owned,below),"receipt: every helper of the body is a native copy");
        auto low=all;low.written[0]=low.copied[0]=0b0011;
        check(a::ReceiptServes(low,owned,below),"receipt: one below a hand was left out");
        auto changed=all;changed.copied[0]=0b0011;
        check(!a::ReceiptServes(changed,owned,below),"receipt: one below a hand was written with something else");
        auto missing=all;missing.written[0]=missing.copied[0]=0b0101;
        check(!a::ReceiptServes(missing,owned,below),"receipt: one above the hands was left out");
        auto other=all;other.copied[3]=0;
        check(!a::ReceiptServes(other,owned,below),"receipt: the last listed helper was written with something else");
        auto foreign=all;foreign.written[0]|=0b1000;
        check(a::ReceiptServes(foreign,owned,below),"receipt: helpers of the other body do not count");
        check(!a::ReceiptServes(mc::Receipt{},owned,below),"receipt: an empty cycle");
        check(!a::SnapshotUsable(a::Route::Published,true,true,0.0f,true)&&a::SnapshotUsable(a::Route::Published,true,true,1.0f,true),
              "published path needs a positive weight");
        check(a::SnapshotUsable(a::Route::ZeroWritten,true,true,0.0f,true)&&a::SnapshotUsable(a::Route::ZeroReference,true,true,0.0f,true),
              "zero routes accept a weight-0 snapshot");
        check(!a::SnapshotUsable(a::Route::ZeroWritten,true,false,0.0f,true)&&!a::SnapshotUsable(a::Route::ZeroWritten,true,true,0.0f,false)&&
              !a::SnapshotUsable(a::Route::ZeroWritten,false,true,0.0f,true),"zero routes still need a fresh snapshot of the same rig");
        // the carried reference
        check(a::ReferenceUsable(true,true,100,150,100),"reference of the same plan within the age limit: usable");
        check(!a::ReferenceUsable(false,true,100,150,100)&&!a::ReferenceUsable(true,false,100,150,100)&&!a::ReferenceUsable(true,true,100,201,100)&&
              !a::ReferenceUsable(true,true,0,50,100)&&!a::ReferenceUsable(true,true,100,99,100)&&!a::ReferenceUsable(true,true,100,150,0),
              "reference invalid, of another plan, too old, never set, from the future or without an age limit: not usable");
    }
    // --- weight-0 writers: offset arithmetic (mm/BodyHelperCarry.hpp)
    {
        namespace cy=utpp::mm::helpercarry;
        namespace hp=utpp::mm::helperpatch;
        auto rec=[](float tx,float ty,float tz,float angleDeg){
            std::array<float,hp::kRecordFloats> r{};const float h=angleDeg*3.14159265f/360.f;
            r[0]=tx;r[1]=ty;r[2]=tz;r[3]=0.25f;r[4]=0;r[5]=0;r[6]=std::sin(h);r[7]=std::cos(h);r[8]=r[9]=r[10]=1.f;r[11]=0.5f;return r;};
        hp::Patch p;p.count=2;
        p.before[0]=rec(0.10f,0.f,0.f,0.f);p.after[0]=rec(0.09f,0.f,0.f,0.f);     // engine 1 cm beside the graph
        p.before[1]=rec(0.f,0.2f,0.f,10.f);p.after[1]=rec(0.f,0.2f,0.f,10.f);     // engine equal to the graph
        cy::Offsets off{};
        check(cy::Measure(p,off),"measure: offsets of two records");
        check(std::fabs(off[0].t.x-0.01f)<1e-6f&&std::fabs(off[1].t.x)<1e-6f&&std::fabs(off[1].t.y)<1e-6f,"measure: the engine deviation, identity where equal");
        // the graph of the next (written) frame turned by 30 degrees: the deviation turns with the helper frame, its length is kept
        hp::Patch q=p;q.after[0]=rec(0.09f,0.f,0.f,30.f);q.after[1]=rec(0.f,0.25f,0.f,40.f);
        const auto g0=q.after[0],g1=q.after[1];
        check(cy::Apply(q,off,false),"apply: graph * offset");
        const float dx=q.after[0][0]-g0[0],dy=q.after[0][1]-g0[1];
        check(std::fabs(std::sqrt(dx*dx+dy*dy)-0.01f)<1e-6f&&std::fabs(dy-0.01f*std::sin(30.f*3.14159265f/180.f))<1e-6f,
              "apply: the 1 cm deviation is kept in the helper's own frame");
        check(std::fabs(q.after[1][1]-g1[1])<1e-6f&&std::fabs(q.after[1][7]-g1[7])<1e-6f,"apply: a record without deviation keeps the graph value");
        check(q.after[0][3]==0.25f&&q.after[0][11]==0.5f,"apply: padding floats keep their bytes");
        hp::Patch same=p;
        check(cy::Apply(same,off,true)&&same.after[0]==p.after[0],"apply with the identity: the patch is unchanged");
        hp::Patch bad=p;bad.after[0][4]=NAN;const auto keep=bad.after[1];
        check(!cy::Apply(bad,off,false)&&bad.after[1]==keep,"apply: an undecodable record fails and leaves the patch unchanged");
        // blend: carried identity -> live 1 cm, linear in time
        cy::Offsets live=off,out{};
        check(cy::Blend(off,true,live,2,0.25f,out)&&std::fabs(out[0].t.x-0.0025f)<1e-6f,"blend: a quarter of the way from the carried identity to the live offset");
        check(cy::Blend(off,false,live,2,0.f,out)&&std::fabs(out[0].t.x-0.01f)<1e-6f,"blend at 0: the carried offset");
        check(!cy::Blend(off,false,live,2,1.5f,out)&&!cy::Blend(off,false,live,2,-0.1f,out),"blend: weight outside 0..1 refused");
        // fade weight: 0 at the written frame, linear, 1 from kFadeSeconds on, 1 without a written frame
        const int64_t hz=1000000;
        check(cy::FadeAlpha(5000000,5000000,hz)==0.f&&std::fabs(cy::FadeAlpha(5100000,5000000,hz)-0.1f/cy::kFadeSeconds)<1e-5f,"fade weight: 0 at the written frame, linear after it");
        check(cy::FadeAlpha(5000000+int64_t(cy::kFadeSeconds*hz),5000000,hz)==1.f&&cy::FadeAlpha(9000000,5000000,hz)==1.f,"fade weight: 1 from the fade time on");
        check(cy::FadeAlpha(5000000,0,hz)==1.f&&cy::FadeAlpha(4000000,5000000,hz)==1.f&&cy::FadeAlpha(5000000,4000000,0)==1.f,
              "fade weight: no written frame, clock going back or no clock: no fade");
    }
    std::printf("%d checks, %d failures\n",checks,failures);
    return failures?1:0;
}
