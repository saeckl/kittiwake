#define KGP_BLE_HOST_TEST 1
#include <CommonCrypto/CommonDigest.h>
#include <cstdio>
#include <vector>
#include "KGPBLEQualify.hpp"
using namespace KGPBLE;
static bool h(const uint8_t*b,size_t n,uint8_t*o){CC_SHA256(b,(CC_LONG)n,o);return true;}
static void hx(const uint8_t*b,unsigned n){for(unsigned i=0;i<n;++i)printf("%s0x%02x",i?",":"",b[i]);}
int main(int c,char**v){FILE*f=fopen(v[1],"rb");std::vector<uint8_t> d;uint8_t buf[65536];size_t r;while((r=fread(buf,1,sizeof buf,f))>0)d.insert(d.end(),buf,buf+r);
 Plan p;uint32_t det;if(qualify(d.data(),d.size(),h,p,&det)!=Good){puts("FAIL");return 1;}
 printf("static const Plan plan25G450={0x%llx,0x%llx,{",p.sliceOffset,p.sliceSize);hx(p.cdhash,20);printf("},{\n");
 for(int i=0;i<8;++i){auto&e=p.edits[i];printf(" {0x%llx,%u,{",e.fileOffset,e.length);hx(e.find,20);printf("},{");hx(e.replace,20);printf("}},\n");}
 printf("},{\n");for(unsigned i=0;i<p.pageCount;++i){printf(" {0x%llx,{",p.pages[i].offset);hx(p.pages[i].sha256,32);printf("}},\n");}
 printf("},%u};\n",p.pageCount);}
