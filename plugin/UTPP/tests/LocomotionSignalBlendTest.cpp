#include "../src/mm/LocomotionSignalBlend.hpp"
#include <cstdio>
#include <limits>
using namespace utpp::mm::locosignal;
#define CHECK(x) do { if (!(x)) { std::printf("FAIL line %d: %s\n", __LINE__, #x); return 1; } ++checks; } while (false)
int main(){int checks=0;Blend b;Sample a{{0,7.650717f},0,{.232027f,0}},c{{0,7.029675f},0,{0,.978448f}};
 auto same=[](const Sample&a,const Sample&b){return a.rootVel[0]==b.rootVel[0]&&a.rootVel[1]==b.rootVel[1]&&a.rootYawRate==b.rootYawRate&&a.contact[0]==b.contact[0]&&a.contact[1]==b.contact[1];};
 CHECK(same(b.Update(a,true,.5f,.016f),a));
 CHECK(same(b.Update(c,false,.5f,.016f),c));
 b.Update(a,false,.5f,0);CHECK(same(b.Update(c,true,.5f,.016f),a));
 auto mid=b.Update(c,false,.5f,.25f);CHECK(mid.rootVel[1]<a.rootVel[1]&&mid.rootVel[1]>c.rootVel[1]);CHECK(mid.contact[1]>0&&mid.contact[1]<c.contact[1]);
 CHECK(same(b.Update(a,true,.5f,.016f),mid));CHECK(same(b.Update(a,false,.5f,.5f),a));
 CHECK(same(b.Update(c,true,0,.016f),c));
 b.Update(a,true,.5f,0);b.ClearContacts();CHECK(b.Output().contact[0]==0&&b.Output().contact[1]==0);
 b.Reset();CHECK(same(b.Update(c,false,.5f,.016f),c)); // rig/skip/traversal/FPP reset contract
 Sample bad=c;bad.rootVel[0]=std::numeric_limits<float>::quiet_NaN();CHECK(same(b.Update(bad,false,.5f,.016f),Sample{}));
 CHECK(same(b.Update(a,false,.5f,.016f),a));CHECK(same(b.Update(c,false,.5f,-1),Sample{}));
 // --- Missing cases from the SENTINEL review (gates_report G4): invalid-input reset and active-blend contracts ---
 const float fNaN=std::numeric_limits<float>::quiet_NaN();
 const float fInf=std::numeric_limits<float>::infinity();
 const float fNegInf=-std::numeric_limits<float>::infinity();
 // Put the blend into an active mid-transition state (ready, jumped, blending a -> c at u = 0.5).
 auto activeMid=[&]() -> Sample {
     b.Reset();
     b.Update(a,true,.5f,.016f);
     b.Update(c,true,.5f,.016f);
     return b.Update(c,false,.5f,.25f);
 };
 auto badField=[&](int field,float val) -> Sample {
     Sample s=c;
     switch(field){case 0:s.rootVel[0]=val;break;case 1:s.rootVel[1]=val;break;case 2:s.rootYawRate=val;break;case 3:s.contact[0]=val;break;default:s.contact[1]=val;break;}
     return s;
 };
 // (1) negative dt while the blend is ACTIVE resets it; the old transition is NOT continued after the reset.
 activeMid();
 CHECK(same(b.Update(c,false,.5f,-1.0f),Sample{}));
 CHECK(same(b.Update(c,false,.5f,.016f),c)); // snaps to the target, no continuation of the old blend
 // (2) dt = NaN / +-Inf and duration < 0 / NaN / +-Inf all reset an active blend.
 activeMid();CHECK(same(b.Update(c,false,.5f,fNaN),Sample{}));
 activeMid();CHECK(same(b.Update(c,false,.5f,fInf),Sample{}));
 activeMid();CHECK(same(b.Update(c,false,.5f,fNegInf),Sample{}));
 activeMid();CHECK(same(b.Update(c,false,-1.0f,.016f),Sample{}));
 activeMid();CHECK(same(b.Update(c,false,fNaN,.016f),Sample{}));
 activeMid();CHECK(same(b.Update(c,false,fInf,.016f),Sample{}));
 // (3) NaN / +-Inf in every other Sample field (not just rootVel[0]) resets the blend.
 for(int field=0;field<5;++field){
     activeMid();CHECK(same(b.Update(badField(field,fNaN),false,.5f,.016f),Sample{}));
     activeMid();CHECK(same(b.Update(badField(field,fInf),false,.5f,.016f),Sample{}));
     activeMid();CHECK(same(b.Update(badField(field,fNegInf),false,.5f,.016f),Sample{}));
 }
 // (4a) dt == 0 while active makes no progress (output unchanged).
 activeMid();
 {
     Sample before=b.Output();
     CHECK(same(b.Update(c,false,.5f,0.0f),before));
 }
 // (4b) dt > m_duration while active completes the blend to the target immediately.
 activeMid();
 CHECK(same(b.Update(c,false,.5f,0.9f),c));
 CHECK(same(b.Update(c,false,.5f,.016f),c)); // stays at the target, blend now inactive
 // (4c) ClearContacts() during a blend zeroes contacts in both the output and the stored "from" sample.
 activeMid();
 {
     Sample mid2=b.Output();
     CHECK(mid2.contact[0]>0.0f&&mid2.contact[1]>0.0f); // sanity: contacts are nonzero mid-blend
     b.ClearContacts();
     CHECK(b.Output().contact[0]==0.0f&&b.Output().contact[1]==0.0f);
     Sample after=b.Update(c,false,.5f,.1f); // continue: contacts interpolate from 0 toward the target
     CHECK(after.contact[0]>=0.0f&&after.contact[0]<=c.contact[0]);
     CHECK(after.contact[1]>=0.0f&&after.contact[1]<=c.contact[1]);
 }
 std::printf("Locomotion signal continuity: %d PASS\n",checks);
}
