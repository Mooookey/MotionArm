#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>

namespace robot {
// Bounded, allocation-free SHA-256 for the upload buffer. Also host-testable.
inline uint32_t shaRotate(uint32_t x,unsigned n){return (x>>n)|(x<<(32-n));}
inline void sha256(const uint8_t *data,size_t length,uint8_t out[32]) {
  static constexpr uint32_t k[64]={
    0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
    0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
    0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
    0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
    0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
    0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
    0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
    0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
  uint32_t h[8]={0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
  const size_t blocks=(length+9+63)/64;
  for(size_t block=0;block<blocks;++block) {
    uint8_t bytes[64]{};
    for(unsigned j=0;j<64;++j){const size_t at=block*64+j;
      if(at<length)bytes[j]=data[at];else if(at==length)bytes[j]=0x80;
      if(at>=blocks*64-8)bytes[j]=uint8_t((uint64_t(length)*8)>>((blocks*64-1-at)*8));
    }
    uint32_t w[64];for(unsigned j=0;j<16;++j)w[j]=(uint32_t(bytes[4*j])<<24)|(uint32_t(bytes[4*j+1])<<16)|(uint32_t(bytes[4*j+2])<<8)|bytes[4*j+3];
    for(unsigned j=16;j<64;++j){const uint32_t a=w[j-15],b=w[j-2];
      w[j]=w[j-16]+(shaRotate(a,7)^shaRotate(a,18)^(a>>3))+w[j-7]+(shaRotate(b,17)^shaRotate(b,19)^(b>>10));}
    uint32_t a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],z=h[7];
    for(unsigned j=0;j<64;++j){const uint32_t t=z+(shaRotate(e,6)^shaRotate(e,11)^shaRotate(e,25))+((e&f)^((~e)&g))+k[j]+w[j];
      const uint32_t u=(shaRotate(a,2)^shaRotate(a,13)^shaRotate(a,22))+((a&b)^(a&c)^(b&c));
      z=g;g=f;f=e;e=d+t;d=c;c=b;b=a;a=t+u;}
    h[0]+=a;h[1]+=b;h[2]+=c;h[3]+=d;h[4]+=e;h[5]+=f;h[6]+=g;h[7]+=z;
  }
  for(unsigned j=0;j<32;++j)out[j]=uint8_t(h[j/4]>>(24-8*(j%4)));
}
inline int hexNibble(char c){return c>='0'&&c<='9'?c-'0':c>='a'&&c<='f'?c-'a'+10:c>='A'&&c<='F'?c-'A'+10:-1;}
inline bool decodeHex(const char *text,uint8_t *out,size_t count) {
  if(!text||std::strlen(text)!=2*count)return false;
  for(size_t i=0;i<count;++i){const int a=hexNibble(text[2*i]),b=hexNibble(text[2*i+1]);if(a<0||b<0)return false;out[i]=uint8_t((a<<4)|b);}return true;
}
inline bool hexId(const char *text){uint8_t bytes[16];return decodeHex(text,bytes,16);}
}
