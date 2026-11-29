/* Front-only Safety. Jerry always owns yaw and lateral navigation. */
static ranger_t pairFrozenRanges;
static bool pairFrozen, pairBraking, pairHaveFrame;
static uint32_t pairLastSeq;

static void nativePairReset(void) {
  pairActive=pairEnable!=0;pairFreezeActive=pairFreeze!=0;
  pairFrozen=pairBraking=pairHaveFrame=false;pairLastSeq=0;
  pairState=pairReason=0;pairInterventions=pairResumes=0;
  pairMinGap=pairAge=pairFrontRange=pairStopDistance=0.f;
}

static void nativePairNav(const navEstimate_t *e,TickType_t now,wedgebugOutput_t *out) {
  float t=(float)msSince(navStartTick,now)/1000.f;
  bool freezing=pairFreezeActive&&t>=10.f&&t<10.8f;
  if(!pairHaveFrame||pairLastSeq!=rg.seq) {
    if(!freezing)pairFrozenRanges=rg;
    pairLastSeq=rg.seq;pairHaveFrame=true;
  }
  pairFrozen=freezing;
  const ranger_t *input=freezing?&pairFrozenRanges:&rg;
  pairAge=(float)msSince(input->tick,now)/1000.f;
  pairFrontRange=input->r[0];pairMinGap=pairFrontRange-.085f;
  float forward=e->vx*cosf(e->yaw)+e->vy*sinf(e->yaw);
  pairStopDistance=frontSafetyStopDistance(forward);
  if(pairActive&&(!input->seq||pairAge>.35f)) {
    memset(out,0,sizeof(*out));pairState=3;pairReason=3;
    sendHover(0.f,0.f,frame.height,0.f);
    DEBUG_PRINT("Safety Ranger data stale; landing\n");beginLand(17,e,now);return;
  }
  /* Original Jerry navigation runs every tick, including while braking. */
  if(freezing) {
    ranger_t live=rg;rg=pairFrozenRanges;navStep(e,now,out);rg=live;
  } else navStep(e,now,out);
  if(!pairActive)return;
  bool brake=frontSafetyBrake(pairFrontRange,forward,out->vxBody);
  pairState=brake?2:0;pairReason=brake?2:0;
  if(brake) {
    if(!pairBraking)pairInterventions++;
    out->vxBody=0.f;
    if(nav.mode!=WEDGEBUG_DONE&&
       !(nav.mode==WEDGEBUG_AVOID&&nav.phase==WEDGEBUG_PHASE_SWEEP)) {
      /* Stop may be outside dSweep=.3m. Jerry's existing SWEEP_STOP stage
       * already brakes before turning. Do not add a second stopped test,
       * clearance gate, yaw controller, retreat, or recovery timeout. */
      wedgebugResume(&nav,e->x,e->y,e->yaw,t);
      pairResumes++;
      DEBUG_PRINT("Safety front stop; original Jerry scan requested\n");
    }
  }
  pairBraking=brake;
}
