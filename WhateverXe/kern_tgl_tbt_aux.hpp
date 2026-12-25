// Tiger Lake Thunderbolt-alt AUX qualification probe (native DPCD reads only).
// Register sequence follows Linux v6.12 intel_dp_aux.c and
// intel_display_power_well.c (icl_tc_phy_aux_power_well_enable). It proves
// that a firmware-built DP tunnel answers AUX; it does not train or scan out.
#ifndef kern_tgl_tbt_aux_hpp
#define kern_tgl_tbt_aux_hpp
#include <stdint.h>

struct TGLTBTAux {
 static constexpr uint32_t HPD=0x44470,WellControl=0x45444;
 static constexpr uint32_t Busy=1U<<31,Done=1U<<30,Timeout=1U<<28,ReceiveError=1U<<25,TBT=1U<<11;
 static constexpr uint32_t W1C=Done|Timeout|ReceiveError;
 // Hardware keeps the last reply length here; it is not a setting.
 static constexpr uint32_t LastSize=0x1FU<<20;
 enum class Status:uint32_t {NotRun,Success,NoSink,Unavailable,InUse,NoAnswer,ShortReply,Rejected,RestoreFailed};
 struct Port {
  Status status {Status::NotRun};
  uint32_t controlBefore {},controlAfter {},wellBefore {},wellHeld {},wellAfter {},lastStatus {},reply {};
  uint8_t caps[16] {},extended[16] {},mst {};
  bool haveExtended {},haveMST {},restored {};
 };
 struct Result { uint32_t hpd {};Port ports[4]; };

 static constexpr uint32_t control(unsigned tc){return 0x64310+0x100*tc;}
 // Driver well indices: AUX_TC1 is 3 and AUX_TBT1 is 9; REQ is 2<<(2*idx).
 static constexpr uint32_t request(unsigned tc){return 2U<<(2*(9+tc));}
 static constexpr uint32_t powered(unsigned tc){return 1U<<(2*(9+tc));}
 // Only the Thunderbolt live bit: ordinary DP-alt belongs to the native path.
 static bool selected(uint32_t hpd,unsigned tc){
  return tc<4 && hpd!=UINT32_MAX && (hpd&(1U<<tc)) && !(hpd&(1U<<(16+tc)));
 }

 // Caller holds TC-cold blocked and PG1..PG4, excludes every other AUX and
 // power-well user for the whole call, and owns the live MMIO mapping.
 template<class IO> static void run(IO &io,Result &r){
  if(!io.readable(HPD))return;
  r.hpd=io.read(HPD);
  for(unsigned tc=0;tc<4;++tc){
   if(selected(r.hpd,tc))probe(io,tc,r.ports[tc]);
   else r.ports[tc].status=Status::NoSink;
  }
 }

private:
 template<class IO> static void probe(IO &io,unsigned tc,Port &p){
  const auto ctl=control(tc);
  p.status=Status::Unavailable;
  if(!io.readable(ctl+0x14) || !io.readable(WellControl))return;
  p.controlBefore=io.read(ctl);p.wellBefore=io.read(WellControl);
  if(p.controlBefore==UINT32_MAX || p.wellBefore==UINT32_MAX)return;
  if(p.controlBefore&Busy){p.status=Status::InUse;return;}
  io.write(ctl,(p.controlBefore&~W1C)|TBT);
  const bool ownRequest=!(p.wellBefore&request(tc));
  if(ownRequest)io.write(WellControl,p.wellBefore|request(tc));
  // The state bit may legitimately stay clear while a tunnel is down. As in
  // Linux, record it and let the AUX reply decide.
  for(unsigned waited=0;;waited+=10){
   p.wellHeld=io.read(WellControl);
   if((p.wellHeld&powered(tc)) || waited>=5000)break;
   io.delayUs(10);
  }
  p.status=read(io,ctl,0x0000,16,p.caps,p);
  if(p.status==Status::Success){
   p.haveMST=read(io,ctl,0x0021,1,&p.mst,p)==Status::Success;
   if(p.caps[0x0E]&0x80)p.haveExtended=read(io,ctl,0x2200,16,p.extended,p)==Status::Success;
  }
  restore(io,tc,ownRequest,p);
 }

 template<class IO> static void restore(IO &io,unsigned tc,bool ownRequest,Port &p){
  const auto ctl=control(tc);
  bool idle=waitIdle(io,ctl);
  if(ownRequest){
   const auto now=io.read(WellControl);
   if(now!=UINT32_MAX)io.write(WellControl,now&~request(tc));
   for(unsigned waited=0;waited<1000 && (io.read(WellControl)&powered(tc));waited+=10)io.delayUs(10);
  }
  // Never acknowledge an inherited status bit or start a command here.
  if(idle)io.write(ctl,p.controlBefore&~(W1C|Busy));
  p.controlAfter=io.read(ctl);p.wellAfter=io.read(WellControl);
  p.restored=idle && p.controlAfter!=UINT32_MAX && p.wellAfter!=UINT32_MAX &&
   !((p.controlAfter^p.controlBefore)&~(W1C|LastSize)) &&
   (p.wellAfter&request(tc))==(p.wellBefore&request(tc));
  if(!p.restored)p.status=Status::RestoreFailed;
 }

 template<class IO> static bool waitIdle(IO &io,uint32_t ctl){
  for(unsigned waited=0;waited<=10000;waited+=20){
   const auto v=io.read(ctl);
   if(v==UINT32_MAX)return false;
   if(!(v&Busy))return true;
   io.delayUs(20);
  }
  return false;
 }

 template<class IO> static Status read(IO &io,uint32_t ctl,uint32_t address,unsigned length,uint8_t *out,Port &p){
  // Native AUX read (9), 20-bit address, length-1; big-endian data registers.
  const uint32_t header=(0x9U<<28)|((address&0xFFFFF)<<8)|(length-1);
  const uint32_t send=Done|Timeout|ReceiveError|(3U<<26)|(4U<<20)|TBT|(17U<<5)|31U|Busy;
  Status last=Status::NoAnswer;
  for(unsigned attempt=0;attempt<8;++attempt){
   if(!waitIdle(io,ctl))return Status::InUse;
   io.write(ctl+4,header);
   io.write(ctl,send); // bit29 stays clear: completion is polled, never an IRQ
   if(!waitIdle(io,ctl)){p.lastStatus=io.read(ctl);return Status::NoAnswer;}
   const auto status=io.read(ctl);p.lastStatus=status;
   uint32_t data[5];
   for(unsigned i=0;i<5;++i)data[i]=io.read(ctl+4+4*i);
   io.write(ctl,(status&~Busy)|W1C);
   last=Status::NoAnswer;
   if(status&(Timeout|ReceiveError)){io.delayUs(400);continue;}
   if(!(status&Done))continue;
   const unsigned bytes=(status>>20)&0x1F;
   last=Status::ShortReply;
   if(!bytes || bytes>20){io.delayUs(400);continue;}
   p.reply=data[0]>>28;
   if(p.reply==2){last=Status::NoAnswer;io.delayUs(500);continue;} // DEFER
   if(p.reply)return Status::Rejected;
   if(bytes<length+1){io.delayUs(400);continue;}
   for(unsigned i=0;i<length;++i){const auto n=i+1;out[i]=uint8_t(data[n/4]>>(24-8*(n%4)));}
   return Status::Success;
  }
  return last;
 }
};
#endif
