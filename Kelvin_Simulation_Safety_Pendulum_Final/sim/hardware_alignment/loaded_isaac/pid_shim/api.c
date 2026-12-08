#include <stdarg.h>
#include <stdio.h>
#include <setjmp.h>
#include "mex.h"
static jmp_buf failure;
static char error_message[1024];
void loaded_mex_fail(const char*id,const char*format,...){(void)id;va_list args;va_start(args,format);vsnprintf(error_message,sizeof(error_message),format,args);va_end(args);longjmp(failure,1);}
/* Same original C PID/mixer, filter and equilibrium-state initialization as MATLAB. */
#include "pendulum_pid_mex.c"
const char*lp_error(void){return error_message;}
static mxArray op(const char*s){mxArray a={0};a.kind=1;a.text=(char*)s;return a;}
static mxArray vec(const double*p,size_t n){mxArray a={0};a.n=n;a.data=(double*)p;return a;}
int lp_reset(void){if(setjmp(failure))return 1;mxArray name=op("reset");const mxArray*in[]={&name};mexFunction(0,NULL,1,in);return 0;}
int lp_trim(const double*state,const double*target,double force){if(setjmp(failure))return 1;mxArray name=op("trim"),s=vec(state,13),t=vec(target,5),f=vec(&force,1);const mxArray*in[]={&name,&s,&t,&f};mexFunction(0,NULL,4,in);return 0;}
int lp_step(const double*state,const double*target,double*out){if(setjmp(failure))return 1;mxArray name=op("step"),s=vec(state,13),t=vec(target,5);const mxArray*in[]={&name,&s,&t};mxArray*result=NULL;mexFunction(1,&result,3,in);memcpy(out,result->data,10*sizeof(double));mxDestroyArray(result);return 0;}
