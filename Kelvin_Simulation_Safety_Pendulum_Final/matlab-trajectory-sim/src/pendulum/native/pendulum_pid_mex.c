/* MATLAB bridge to the repository's UNMODIFIED firmware PID and mixer.
 * One process-global controller; reset before each independent run.
 * State: [world p(3), world v(3), body-to-world quaternion wxyz(4), body omega(3)].
 * Target: [body vx, body vy, world z, RH yaw rate, mode]; mode=1 uses absolute XY.
 * Output: [thrust N, body torque Nm(3), rotor forces N(4), saturated, collective].
 */
#include "mex.h"
#include <math.h>
#include <string.h>
#include "controller_pid.h"
#include "power_distribution.h"
#include "platform_defaults.h"
#include "filter.h"
/* Include this unmodified translation unit so a simulation-only equilibrium
 * initializer can set its private integral STATE, never its gains. */
#include "position_controller_pid.c"

static control_t control;
static uint32_t tick;
static int primed;
static lpf2pData gyro_filter[3];

static void finite_vector(const mxArray *a, size_t n) {
  if (!mxIsDouble(a) || mxIsComplex(a) || mxGetNumberOfElements(a)!=n)
    mexErrMsgIdAndTxt("pendulum:pidInput", "Expected a real double vector of length %u", (unsigned)n);
  const double *x=mxGetPr(a);
  for (size_t i=0;i<n;i++) if (!mxIsFinite(x[i]))
    mexErrMsgIdAndTxt("pendulum:pidInput", "Controller inputs must be finite");
}

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[]) {
  char command[24];
  if (nrhs<1 || !mxIsChar(prhs[0]) || mxGetString(prhs[0],command,sizeof(command)))
    mexErrMsgIdAndTxt("pendulum:pidInput", "Use reset, info, or step");
  if (!strcmp(command,"reset")) {
    if (nrhs!=1 || nlhs!=0) mexErrMsgIdAndTxt("pendulum:pidInput","reset takes no inputs/outputs");
    controllerPidInit(); memset(&control,0,sizeof(control)); tick=0; primed=0;
    for (int i=0;i<3;i++) lpf2pInit(&gyro_filter[i],1000.0f,80.0f);
    return;
  }
  if (!strcmp(command,"info")) {
    if (nrhs!=1 || nlhs!=1) mexErrMsgIdAndTxt("pendulum:pidInput","info requires one output");
    const char *names[]={"profile","velocity_gains","position_z_gains","roll_pitch_rate_gains","thrust_max_N","thrust_to_torque_m","main_hz","position_hz","attitude_hz"};
    plhs[0]=mxCreateStructMatrix(1,1,9,names);
#if defined(CONFIG_CRAZYFLIE_21_PLUS)
    mxSetField(plhs[0],0,"profile",mxCreateString("CF2 47-17 propellers; stock PID gains; ideal force actuators"));
#else
    mxSetField(plhs[0],0,"profile",mxCreateString("CF2 legacy propellers; stock PID gains; ideal force actuators"));
#endif
    const double gains[3][3]={{PID_VEL_X_KP,PID_VEL_X_KI,PID_VEL_X_KD},{PID_POS_Z_KP,PID_POS_Z_KI,PID_POS_Z_KD},{PID_ROLL_RATE_KP,PID_ROLL_RATE_KI,PID_ROLL_RATE_KD}};
    for (int i=0;i<3;i++) { mxArray *a=mxCreateDoubleMatrix(1,3,mxREAL); memcpy(mxGetPr(a),gains[i],3*sizeof(double)); mxSetField(plhs[0],0,names[i+1],a); }
    mxSetField(plhs[0],0,names[4],mxCreateDoubleScalar(THRUST_MAX));
    mxSetField(plhs[0],0,names[5],mxCreateDoubleScalar(THRUST2TORQUE));
    mxSetField(plhs[0],0,names[6],mxCreateDoubleScalar(RATE_MAIN_LOOP));
    mxSetField(plhs[0],0,names[7],mxCreateDoubleScalar(POSITION_RATE));
    mxSetField(plhs[0],0,names[8],mxCreateDoubleScalar(ATTITUDE_RATE));
    return;
  }
  if (!strcmp(command,"trim")) {
    if (nrhs!=4 || nlhs!=0) mexErrMsgIdAndTxt("pendulum:pidInput","trim takes state, target, hover thrust");
    finite_vector(prhs[1],13);finite_vector(prhs[2],5);finite_vector(prhs[3],1);
    double force=mxGetScalar(prhs[3]);
    if (force<=0 || force>=4*THRUST_MAX || this.pidVZ.pid.ki<=0)
      mexErrMsgIdAndTxt("pendulum:pidInput","Hover trim must lie inside actuator limits");
    mxArray *reset=mxCreateString("reset");const mxArray *ri[]={reset};mexFunction(0,NULL,1,ri);mxDestroyArray(reset);
    mxArray *step=mxCreateString("step"),*discard=NULL;
    const mxArray *si[]={step,prhs[1],prhs[2]};mexFunction(1,&discard,3,si);mxDestroyArray(step);mxDestroyArray(discard);
    double collective=force/(4*THRUST_MAX)*65535.0;
    this.pidVZ.pid.integ=(collective-this.thrustBase)/(thrustScale*this.pidVZ.pid.ki);
    this.pidVZ.pid.outI=this.pidVZ.pid.ki*this.pidVZ.pid.integ;
    control.thrust=collective;
    tick=0; /* Recompute the controller's held actuatorThrust on first physical tick. */
    return;
  }
  if (strcmp(command,"step") || nrhs!=3 || nlhs!=1)
    mexErrMsgIdAndTxt("pendulum:pidInput","step requires state, target, and one output");
  finite_vector(prhs[1],13); finite_vector(prhs[2],5);
  const double *x=mxGetPr(prhs[1]), *u=mxGetPr(prhs[2]);
  if (u[4]!=0 && u[4]!=1 && u[4]!=2) mexErrMsgIdAndTxt("pendulum:pidInput","mode must be 0, 1 or 2");
  double qw=x[6],qx=x[7],qy=x[8],qz=x[9],norm=sqrt(qw*qw+qx*qx+qy*qy+qz*qz);
  if (norm<1e-12) mexErrMsgIdAndTxt("pendulum:pidInput","Quaternion is zero");
  qw/=norm;qx/=norm;qy/=norm;qz/=norm;
  const double rad=180.0/M_PI;
  state_t state={0}; sensorData_t sensors={0}; setpoint_t sp={0};
  state.position.x=x[0];state.position.y=x[1];state.position.z=x[2];
  state.velocity.x=x[3];state.velocity.y=x[4];state.velocity.z=x[5];
  state.attitudeQuaternion.w=qw;state.attitudeQuaternion.x=qx;state.attitudeQuaternion.y=qy;state.attitudeQuaternion.z=qz;
  state.attitude.roll=rad*atan2(2*(qw*qx+qy*qz),1-2*(qx*qx+qy*qy));
  state.attitude.pitch=-rad*asin(fmax(-1.,fmin(1.,2*(qw*qy-qz*qx))));
  state.attitude.yaw=rad*atan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz));
  if (!primed) {
    setpoint_t zero={0}; controllerPid(&control,&zero,&sensors,&state,0);
    for (int i=0;i<3;i++) lpf2pReset(&gyro_filter[i],rad*x[10+i]);
    primed=1;
  }
  sensors.gyro.x=lpf2pApply(&gyro_filter[0],rad*x[10]);
  sensors.gyro.y=lpf2pApply(&gyro_filter[1],rad*x[11]);
  sensors.gyro.z=lpf2pApply(&gyro_filter[2],rad*x[12]); sensors.acc.z=1;
  sp.mode.z=modeAbs; sp.position.z=u[2]; sp.mode.yaw=modeVelocity; sp.attitudeRate.yaw=rad*u[3];
  if (u[4]==1 || u[4]==2) { sp.mode.x=sp.mode.y=modeAbs;sp.position.x=u[0];sp.position.y=u[1]; }
  else { sp.mode.x=sp.mode.y=modeVelocity;sp.velocity_body=true;sp.velocity.x=u[0];sp.velocity.y=u[1]; }
  if (u[4]==2) { sp.mode.yaw=modeAbs;sp.attitude.yaw=rad*u[3]; }
  controllerPid(&control,&sp,&sensors,&state,tick++);
  motors_thrust_uncapped_t raw={0}; motors_thrust_pwm_t capped={0};
  powerDistribution(&control,&raw); int saturated=powerDistributionCap(&raw,&capped);
  plhs[0]=mxCreateDoubleMatrix(10,1,mxREAL);double *out=mxGetPr(plhs[0]);
  const double a=ARM_LENGTH/sqrt(2.);
  const double px[4]={a,-a,-a,a},py[4]={-a,-a,a,a},yaw_sign[4]={-1,1,-1,1};
  for (int i=0;i<4;i++) {
    double f=capped.list[i]*(THRUST_MAX/65535.0);if (f<THRUST_MIN) f=0;
    out[4+i]=f;out[0]+=f;out[1]+=py[i]*f;out[2]-=px[i]*f;out[3]+=yaw_sign[i]*THRUST2TORQUE*f;
    if ((int32_t)capped.list[i]!=raw.list[i]) saturated=1;
  }
  out[8]=saturated;out[9]=control.thrust;
}
