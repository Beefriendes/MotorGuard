#include "mg1.hpp"
#include <algorithm>
namespace a3::mg1 {
u16 crc(const u8* p,std::size_t n){
    u16 x=0xffff;
    for(std::size_t i=0;i<n;++i){x^=u16(p[i])<<8;for(int b=0;b<8;++b)x=u16((x&0x8000)?(x<<1)^0x1021:x<<1);}
    return x;
}
Frame encode(const Packet& p){
    Frame f{}; if(p.len>64)return f;
    std::array<u8,82> raw{};
    raw[0]=1;raw[1]=p.type;put16(&raw[2],p.len);put32(&raw[4],p.boot);put32(&raw[8],p.seq);put32(&raw[12],p.uptime);
    std::copy_n(p.p.begin(),p.len,raw.begin()+16);
    put16(&raw[16+p.len],crc(raw.data(),16+p.len));
    std::size_t pos=1, codepos=0;u8 code=1;
    for(std::size_t i=0;i<std::size_t(18+p.len);++i){
        if(!raw[i]){f.bytes[codepos]=code;codepos=pos++;code=1;}
        else {f.bytes[pos++]=raw[i];++code;} // raw <254 bytes
    }
    f.bytes[codepos]=code; f.bytes[pos++]=0;f.size=pos;return f;
}
bool decode(const Frame& f,Packet& p){
    if(f.size<2 || f.size>84 || f.bytes[f.size-1]!=0)return false;
    std::array<u8,82> raw{};std::size_t i=0,n=0,last=f.size-1;
    while(i<last){
        auto c=f.bytes[i++]; if(!c || std::size_t(c-1)>last-i)return false;
        for(unsigned j=1;j<c;++j){if(n>=raw.size()||!f.bytes[i])return false;raw[n++]=f.bytes[i++];}
        if(c!=255 && i<last){if(n>=raw.size())return false;raw[n++]=0;}
    }
    if(n<18 || raw[0]!=1)return false;
    u16 len=get16(&raw[2]);
    if(len>64 || n!=std::size_t(18+len) || get16(&raw[n-2])!=crc(raw.data(),n-2))return false;
    p={};p.type=raw[1];p.len=len;p.boot=get32(&raw[4]);p.seq=get32(&raw[8]);p.uptime=get32(&raw[12]);
    std::copy_n(raw.begin()+16,len,p.p.begin());return valid_shape(p);
}
bool valid_shape(const Packet& p){
    auto b=p.p.data();if(!p.boot)return false;
    if(p.type==1)return p.len==8 && (b[0]==1||b[0]==2) && !(b[1]&0xf0) && get16(b+2)==0;
    if(p.type==2)return p.len==16 && get16(b+10)<=1000 && b[12]<=5 && !(b[13]&0xf0) && get16(b+14)==0;
    if(p.type!=3||p.len!=24||b[21]||get16(b+22)||(b[19]&0xe0))return false;
    if(b[19]&1)return b[19]==1 && b[18]<=3 && get16(b+16)<=1000 && b[20]<=1;
    return (b[19]&0x1e) && b[18]==255 && b[20]==255 && get16(b+16)==65535;
}
Packet heartbeat(u32 boot,u32 seq,u32 time,u8 role,u8 flags,u32 run){
    Packet p{1,8,boot,seq,time,{}};p.p[0]=role;p.p[1]=flags;put32(p.p.data()+4,run);return p;
}
Packet telemetry(u32 boot,u32 seq,u32 time,u32 run,u16 rpm,u16 mv,std::int16_t ma,u16 duty,u8 state,u8 valid){
    Packet p{2,16,boot,seq,time,{}};auto b=p.p.data();
    put32(b,run);put16(b+4,rpm);put16(b+6,mv);put16(b+8,static_cast<u16>(ma));put16(b+10,duty);b[12]=state;b[13]=valid;return p;
}
Packet diagnosis(u32 boot,u32 seq,u32 time,u32 bboot,u32 run,u32 window,u32 tele,u8 sev,bool valid){
    Packet p{3,24,boot,seq,time,{}};auto b=p.p.data();
    put32(b,bboot);put32(b+4,run);put32(b+8,window);put32(b+12,tele);
    put16(b+16,valid?(sev?700:0):65535);b[18]=valid?sev:255;b[19]=valid?1:4;b[20]=valid?u8(sev!=0):255;return p;
}
}
