// Thunderbolt-alt AUX probe contract against a modeled AUX engine. Register
// addresses, bits and reply framing are written out independently from Linux
// v6.12 intel_dp_aux_regs.h, i915_reg.h and the DisplayPort native AUX syntax.
#include "kern_tgl_tbt_aux.hpp"
#include <cassert>
#include <cstdio>
#include <map>
#include <vector>
struct Dock {
 std::map<uint32_t,uint32_t> r;std::vector<uint32_t> written;
 bool answers=true,stuck=false,tunnelPower=true,extended=true,nack=false;
 unsigned defers=0,shorts=0,commands=0,polls=0,errors=0;uint64_t us=0;
 uint8_t dpcd[0x2210] {};
 Dock(){
  r[0x44470]=1;r[0x45444]=0xC0;r[0x64310]=0x7D4003FF;
  for(unsigned t=1;t<4;++t)r[0x64310+0x100*t]=0x000003FF;
  const uint8_t caps[16]={0x12,0x14,0xC4,1,1,0,1,0,0,0,0,0,0,0,0x80,0};
  for(int i=0;i<16;++i){dpcd[i]=caps[i];dpcd[0x2200+i]=caps[i];}
  dpcd[0x2200]=0x14;dpcd[0x2201]=0x1E;dpcd[0x21]=1;
 }
 bool readable(uint32_t a){return a<0x138130;}
 uint32_t read(uint32_t a){
  if(a==0x45444){auto v=r[a];for(unsigned t=0;t<4;++t)if((v&(1u<<(19+2*t)))&&tunnelPower)v|=1u<<(18+2*t);return v;}
  if(a==0x64310 && polls){--polls;return r[a]|0x80000000u;}
  if(a==0x64310 && stuck && commands)return r[a]|0x80000000u;
  return r[a];
 }
 void write(uint32_t a,uint32_t v){
  written.push_back(a);
  if(a==0x45444){r[a]=v&~0x3FC0000u;r[a]|=v&0x2A80000u;return;}
  if(a!=0x64310){r[a]=v;return;}
  if(!(v&0x80000000u)){const auto sticky=r[a]&0x52000000u&~v;r[a]=(v&~0x53F00000u)|sticky|(r[a]&0x01F00000u);return;}
  ++commands;polls=2;
  assert(v&(1u<<11));                  // routed over Thunderbolt
  assert(!(v&(1u<<29)));               // never raises a native interrupt
  assert(((v>>20)&31)==4 && (v&31)==31 && ((v>>5)&31)==17);
  assert(r[0x45444]&(1u<<19));         // AUX_TBT1 requested while in use
  const auto header=r[0x64314];const auto addr=(header>>8)&0xFFFFF;const unsigned n=(header&0xFF)+1;
  assert(header>>28==9);               // native READ only
  r[a]=v&0x0DFFFFFF&~0x01F00000u; // reply length replaces the field below
  if(!answers){r[a]|=1u<<28;return;}
  if(errors){--errors;r[a]|=(1u<<30)|(1u<<25);return;}
  uint8_t reply[20] {};unsigned count=n+1;
  if(defers){--defers;reply[0]=0x20;count=1;}
  else if(nack){reply[0]=0x10;count=1;}
  else {for(unsigned i=0;i<n;++i)reply[i+1]=dpcd[addr+i];if(shorts){--shorts;count=n;}}
  for(unsigned i=0;i<5;++i)r[0x64314+4*i]=uint32_t(reply[4*i])<<24|reply[4*i+1]<<16|reply[4*i+2]<<8|reply[4*i+3];
  r[a]|=(1u<<30)|(count<<20);
 }
 void delayUs(unsigned n){us+=n;}
};
using S=TGLTBTAux::Status;
static void restored(Dock &d,const TGLTBTAux::Result &r){
 assert(r.ports[0].restored);
 assert((d.r[0x64310]&~0x53F00000u)==(0x7D4003FFu&~0x53F00000u));assert(d.r[0x45444]==0xC0);
}
int main(){
 {Dock d;TGLTBTAux::Result r;TGLTBTAux::run(d,r);auto &p=r.ports[0];
  assert(p.status==S::Success && p.caps[0]==0x12 && p.caps[1]==0x14 && p.caps[2]==0xC4 && p.caps[14]==0x80);
  assert(p.haveMST && p.mst==1 && p.haveExtended && p.extended[0]==0x14 && p.extended[1]==0x1E);
  for(int i=1;i<4;++i)assert(r.ports[i].status==S::NoSink);
  for(auto a:d.written)assert(a==0x45444 || a==0x64310 || a==0x64314);
  restored(d,r);}
 {Dock d;d.dpcd[14]=0;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(r.ports[0].status==S::Success && !r.ports[0].haveExtended);}
 {Dock d;d.defers=3;d.errors=1;d.shorts=1;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(r.ports[0].status==S::Success);restored(d,r);}
 {Dock d;d.tunnelPower=false;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(r.ports[0].status==S::Success);restored(d,r);}
 {Dock d;d.answers=false;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(r.ports[0].status==S::NoAnswer && d.commands<=8);restored(d,r);}
 {Dock d;d.nack=true;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(r.ports[0].status==S::Rejected && r.ports[0].reply==1);restored(d,r);}
 // A hung engine is bounded, releases our power request and is reported.
 {Dock d;d.stuck=true;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(r.ports[0].status==S::RestoreFailed && d.us<100000 && d.r[0x45444]==0xC0);}
 // No Thunderbolt sink, ordinary DP-alt, dead MMIO, or a busy channel: no writes.
 for(uint32_t h:{0u,0x00010000u,0x00010001u,0xFFFFFFFFu}){Dock d;d.r[0x44470]=h;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(d.written.empty() && r.ports[0].status==S::NoSink);}
 {Dock d;d.r[0x64310]|=0x80000000u;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(d.written.empty() && r.ports[0].status==S::InUse);}
 {Dock d;d.r[0x64310]=0xFFFFFFFFu;TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(d.written.empty() && r.ports[0].status==S::Unavailable);}
 // An inherited firmware power request is not ours to drop.
 {Dock d;d.r[0x45444]=0xC0|(1u<<19);TGLTBTAux::Result r;TGLTBTAux::run(d,r);assert(r.ports[0].status==S::Success && (d.r[0x45444]&(1u<<19)));}
 puts("tgl_tbt_aux ok");
}
