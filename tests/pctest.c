#include <stdio.h>
#include "honda_trw_core.h"
#define PKT_LEN 17
static bool decode(const uint8_t* p, HondaFrame* fr) {
    HondaCore c; honda_core_reset(&c);
    const uint32_t head = 0xDAE35u;
    for(int i = 19; i >= 0; i--) honda_push(&c, (head >> i) & 1);
    for(int i = 0; i < PKT_LEN * 8; i++) honda_push(&c, (p[i >> 3] >> (7 - (i & 7))) & 1);
    return honda_try(&c, false, fr);
}
int main(void){ uint8_t b[PKT_LEN]={76,180,211,82,213,44,212,204,180,171,83,75,44,213,76,204,192}; HondaFrame f;
  for(int i=0;i<PKT_LEN;i++) printf("%02X",b[i]); printf("\n");
  if(decode(b,&f)) printf("OK ID %08X %.1f PSI %d C\n",(unsigned)f.id,f.psi,f.temp_c); else printf("FAIL\n"); return 0; }
