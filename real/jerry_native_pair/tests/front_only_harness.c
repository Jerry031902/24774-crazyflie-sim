/* Focused host harness around the production front-only hook, no radio/PID. */
#include "front_safety.h"
#include "wedgebug.h"
#include <math.h>
#include <stdbool.h>
#include <string.h>
#include <stdint.h>
typedef uint32_t TickType_t;
typedef struct {float x,y,vx,vy,yaw,roll,pitch;} navEstimate_t;
typedef struct {float r[4];uint32_t seq;TickType_t tick;} ranger_t;
static ranger_t rg;
static struct {float height;} frame;
static TickType_t navStartTick;
static wedgebug_t nav;
static uint8_t pairEnable,pairFreeze,pairActive,pairFreezeActive,pairState,pairReason;
static uint16_t pairInterventions,pairResumes;
static float pairMinGap,pairAge,pairFrontRange,pairStopDistance;
static float desired[3];static int landed;static bool realNav;
#define DEBUG_PRINT(...) ((void)0)
static uint32_t msSince(uint32_t a,uint32_t b){return b-a;}
static void navStep(const navEstimate_t *e,TickType_t t,wedgebugOutput_t *out){
  if(realNav) {
    wedgebugInput_t in={0};in.t=t/1000.f;in.x=e->x;in.y=e->y;
    in.vx=e->vx;in.vy=e->vy;in.yaw=e->yaw;in.rangeFront=rg.r[0];
    in.rangeLeft=in.rangeBack=in.rangeRight=1.5f;
    wedgebugStep(&nav,&in,out);return;
  }
  (void)e;(void)t;memset(out,0,sizeof(*out));
  out->vxBody=desired[0];out->vyBody=desired[1];out->yawRate=desired[2];
}
static void sendHover(float x,float y,float z,float w){(void)x;(void)y;(void)z;(void)w;}
static void beginLand(int reason,const navEstimate_t *e,TickType_t now){(void)e;(void)now;landed=reason;}
#include "pair_app.inc"
void reset_front(int enabled){
  pairEnable=enabled;pairFreeze=0;frame.height=.3f;navStartTick=0;landed=0;realNav=false;
  desired[0]=.1f;desired[1]=0.f;desired[2]=.7f;
  wedgebugParams_t params;wedgebugDefaultParams(&params);params.dSweep=.3f;
  wedgebugInit(&nav,&params,0.f,0.f);wedgebugAddTarget(&nav,3.f,0.f);nativePairReset();
}
void request_front(float x,float y,float yaw){desired[0]=x;desired[1]=y;desired[2]=yaw;}
void reset_front_freeze(int enabled){reset_front(enabled);pairFreeze=1;nativePairReset();}
void scan_front(void){nav.mode=WEDGEBUG_AVOID;nav.phase=WEDGEBUG_PHASE_SWEEP;}
void step_front(int now,int sample,float front,float speed,float yaw,float *command){
  navEstimate_t e={0};e.yaw=yaw;e.vx=speed*cosf(yaw);e.vy=speed*sinf(yaw);
  rg.seq=(uint32_t)sample/100+1;rg.tick=(uint32_t)sample;
  rg.r[0]=front;rg.r[1]=rg.r[2]=rg.r[3]=.1f; /* Deliberately close sides. */
  wedgebugOutput_t out;
  if(pairActive)nativePairNav(&e,(uint32_t)now,&out);
  else navStep(&e,(uint32_t)now,&out);
  command[0]=out.vxBody;command[1]=out.vyBody;command[2]=out.yawRate;
}
int landed_front(void){return landed;}
int resumes_front(void){return pairResumes;}
int mode_front(void){return nav.mode;}
void real_nav_front(void){realNav=true;}
