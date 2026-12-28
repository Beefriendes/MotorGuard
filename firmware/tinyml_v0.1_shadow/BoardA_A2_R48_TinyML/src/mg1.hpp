#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
namespace a3::mg1 {
using u8=std::uint8_t; using u16=std::uint16_t; using u32=std::uint32_t;
struct Frame { std::array<u8,84> bytes{}; std::size_t size=0; };
struct Packet {u8 type=0; u16 len=0; u32 boot=0,seq=0,uptime=0; std::array<u8,64> p{};};
inline u16 get16(const u8* p){return u16(p[0] | (u16(p[1])<<8));}
inline u32 get32(const u8* p){return u32(p[0]) | (u32(p[1])<<8) | (u32(p[2])<<16) | (u32(p[3])<<24);}
inline void put16(u8* p,u16 x){p[0]=u8(x);p[1]=u8(x>>8);}
inline void put32(u8* p,u32 x){for(unsigned i=0;i<4;++i)p[i]=u8(x>>(8*i));}
u16 crc(const u8* p,std::size_t n);
Frame encode(const Packet& p);
bool decode(const Frame& f,Packet& p);
bool valid_shape(const Packet& p); // both directions; role/direction applied by RX
Packet heartbeat(u32 boot,u32 seq,u32 time,u8 role,u8 flags,u32 run);
Packet telemetry(u32 boot,u32 seq,u32 time,u32 run,u16 rpm,u16 mv,std::int16_t ma,u16 duty,u8 state,u8 valid);
Packet diagnosis(u32 boot,u32 seq,u32 time,u32 bboot,u32 run,u32 window,u32 tele,u8 sev,bool valid=true);
}
