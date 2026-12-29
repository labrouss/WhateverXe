// Thunderbolt-alt DP adaptation. Expected clock values are Linux v6.12's
// tgl_tbt_pll tables; 38.4 MHz is also what i915 programmed on real hardware.
#include "kern_tgl_tbt_dp.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>
int main(){
 const uint32_t want[]={0x01000043,0x00C00054,0x00600054};
 for(uint32_t ref=0;ref<8;++ref){
  unsigned long r=0x164100;uint32_t v=0x01c001a5;const bool ok=TGLTBTDP::clock(ref,r,v);
  assert(ok==(ref<3));
  if(ok)assert(r==0x16429C && v==want[ref]);else assert(r==0x164100 && v==0x01c001a5);
  r=0x164104;v=0x450;assert(TGLTBTDP::clock(ref,r,v)==(ref<3));
  if(ref<3)assert(r==0x1642A0 && !v);
 }
 // Combo PLLs, TBT enable, clock routing and Gen12 registers pass unchanged.
 for(unsigned long reg:{0x164000ul,0x164080ul,0x164284ul,0x16428Cul,0x16429Cul,0x1642A0ul,0x46020ul,0x4610Cul,0x164280ul}){
  auto r=reg;uint32_t v=0x1234;assert(!TGLTBTDP::clock(2,r,v) && r==reg && v==0x1234);
 }
 for(unsigned ddi=0;ddi<10;++ddi)for(unsigned bits=0;bits<16;++bits){
  const bool tc=ddi>=3 && ddi<=6;const unsigned i=tc?ddi-3:0;
  const bool chosen=bits&1,fixed=bits&2,tbt=bits&4,alt=bits&8;
  const auto m=TGLTBTDP::mode(ddi,chosen?1u<<ddi:0,uint32_t(fixed)<<(24+i),(uint32_t(tbt)<<i)|(uint32_t(alt)<<(16+i)));
  assert(m==(tc && chosen && tbt && !fixed && !alt?2u:0u));
 }
 assert(!TGLTBTDP::mode(3,8,UINT32_MAX,1) && !TGLTBTDP::mode(3,8,0,UINT32_MAX));
 // Only a mode-2 port whose sink failed both AUX reads is released.
 for(uint32_t native=0;native<6;++native)for(uint32_t a=0;a<3;++a)for(uint32_t c=0;c<3;++c)
  assert(TGLTBTDP::sinkGone(native,a,c)==(native==2 && a && c));
 uint8_t b[2]={0xFF,0xFF};assert(TGLTBTDP::hideMST(0x21,b,1) && b[0]==0xFE && b[1]==0xFF);
 assert(!TGLTBTDP::hideMST(0x21,b,1));b[0]=1;
 assert(!TGLTBTDP::hideMST(0x20,b,1) && !TGLTBTDP::hideMST(0x21,b,2) && !TGLTBTDP::hideMST(0x21,nullptr,1) && b[0]==1);
 puts("tgl_tbt_dp ok");
}
