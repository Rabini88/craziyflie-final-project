#include <assert.h>
#include <stdio.h>
#include "motor_guard.h"
/* 1 ms loop. Returns the ms at which it stops, or -1. */
static int run(int hbEvery, int hbUntil, int pwm, int ms, uint32_t t0, int want){
  motorGuard_t g={0}; uint8_t hb=7;
  motorGuardUpdate(&g,false,hb,0,t0-1);
  for(int t=0;t<ms;t++){ if(hbEvery&&t<hbUntil&&t%hbEvery==0)hb++;
    uint8_t r=motorGuardUpdate(&g,true,hb,pwm,t0+t); if(r){assert(r==want);return t;} }
  return -1; }
int main(void){
  uint32_t starts[]={1000,0xFFFFFFFFu-200,0xFFFFFFFFu-3000};
  for(int i=0;i<3;i++){ uint32_t s=starts[i];
    assert(run(0,0,7000,5000,s,1)==501);                    /* never a heartbeat */
    assert(run(100,1e9,40000,29000,s,0)==-1);               /* normal long run */
    int t=run(100,2050,65535,5000,s,1); assert(t==2501);     /* lost at full power */
    assert(run(100,1e9,40000,40000,s,2)==30001);
    assert(run(100,1e9,65535,40000,s,3)==4001);
    assert(run(100,1e9,65535,2500,s,0)==-1); }
  puts("guard: all cases passed"); }
