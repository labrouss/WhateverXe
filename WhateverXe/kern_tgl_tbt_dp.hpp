// Tiger Lake Thunderbolt-alt DisplayPort adaptation (-wex-tbt-dp).
// The donor implements this transport as port mode 2: AUX TBT routing, the
// AUX_TBT wells, TBT PLL sequencing and DDI clock selection are native. Only
// Gen11 leftovers are corrected here. Values: Linux v6.12 intel_dpll_mgr.c
// (tgl_tbt_pll_*_values, Display WA 22010492432) and i915_reg.h.
#ifndef kern_tgl_tbt_dp_hpp
#define kern_tgl_tbt_dp_hpp
#include <stdint.h>

struct TGLTBTDP {
 static constexpr uint32_t Mode=2;
 // Thunderbolt live only. Ordinary DP-alt and fixed DP keep their own modes.
 static uint32_t mode(uint32_t ddi,uint32_t selected,uint32_t sde,uint32_t hpd) {
  if(ddi<3 || ddi>6 || !(selected&(1U<<ddi)) || sde==UINT32_MAX || hpd==UINT32_MAX)return 0;
  const auto tc=ddi-3;
  return !(sde&(1U<<(24+tc))) && (hpd&(1U<<tc)) && !(hpd&(1U<<(16+tc))) ? Mode : 0;
 }
 // The donor programs the Gen11 TBT PLL divider registers. Gen12 moved both
 // and uses fixed fractional values. refCode is the donor's DSSM[31:29].
 static bool clock(uint32_t refCode,unsigned long &reg,uint32_t &value) {
  if(reg!=0x164100 && reg!=0x164104)return false;
  const bool first=reg==0x164100;
  uint32_t divider=0;
  switch(refCode) {
   case 0: divider=0x43|(0x4000U<<10);break; // 24 MHz
   case 1: divider=0x54|(0x3000U<<10);break; // 19.2 MHz
   case 2: divider=0x54|(0x1800U<<10);break; // 38.4 MHz, halved fraction
   default:return false;
  }
  reg=first?0x16429C:0x1642A0;value=first?divider:0;
  return true;
 }
 // A mode-2 port keeps the donor's AUX_TBT reference, and the PW3 parent lease
 // paired with it, until native mode 0. After an unplug the Thunderbolt live
 // bit can stay set, so HPD alone would keep the port in mode 2 for the rest of
 // the boot and hold the package out of its deepest idle state. Linux takes
 // AUX power per transfer only. The sink decides: two failed DPCD reads on a
 // port already in mode 2 mean nothing is there. Both results are native AUX
 // return codes, 0 = success.
 static bool sinkGone(uint32_t nativeMode,uint32_t first,uint32_t second) {
  return nativeMode==Mode && first && second;
 }
 // Present an MST hub as SST: this backend has no payload/stream support.
 static bool hideMST(uint32_t address,void *data,uint32_t length) {
  if(address!=0x21 || length!=1 || !data)return false;
  auto b=static_cast<uint8_t *>(data);const bool had=*b&1;*b&=0xFE;return had;
 }
};
#endif
