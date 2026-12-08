/* MEX bridge only: includes the exact generated native adapter used by Isaac. */
#include "mex.h"
#include "native_v5_adapter.c"
static void vector(const mxArray *a,size_t n,int allow_unknown) {
 if(!mxIsDouble(a)||mxIsComplex(a)||mxGetNumberOfElements(a)!=n)mexErrMsgIdAndTxt("nativeV5:input","Wrong vector shape");
 if(!allow_unknown)for(size_t i=0;i<n;i++)if(!mxIsFinite(mxGetPr(a)[i]))mexErrMsgIdAndTxt("nativeV5:input","Nonfinite input");
}
void mexFunction(int nlhs,mxArray *plhs[],int nrhs,const mxArray *prhs[]) {
 char op[32];if(nrhs<1||!mxIsChar(prhs[0])||mxGetString(prhs[0],op,sizeof(op)))mexErrMsgIdAndTxt("nativeV5:input","Use init, step, scan or diagnostics");
 if(!strcmp(op,"init")){
  if(nrhs!=2||nlhs)mexErrMsgIdAndTxt("nativeV5:input","init requires 9-vector and no output");vector(prhs[1],9,0);const double*x=mxGetPr(prhs[1]);
  alignmentInit((int)x[0],(int)x[1],x[2],x[3],x[4],x[5],x[6],x[7],x[8]);return;
 }
 if(!strcmp(op,"step")){
  if(nrhs!=7||nlhs!=1)mexErrMsgIdAndTxt("nativeV5:input","step(time,estimate,raw,seq,delivery,direct)");
  vector(prhs[1],1,0);vector(prhs[2],5,0);vector(prhs[3],4,1);vector(prhs[4],1,0);vector(prhs[5],1,0);vector(prhs[6],1,0);
  float e[5],r[4],o[19];for(int i=0;i<5;i++)e[i]=mxGetPr(prhs[2])[i];for(int i=0;i<4;i++)r[i]=mxGetPr(prhs[3])[i];
  alignmentStep((uint32_t)(int64_t)llround(1000*mxGetScalar(prhs[1])),e,r,(uint32_t)mxGetScalar(prhs[4]),
   (uint32_t)(int64_t)llround(1000*mxGetScalar(prhs[5])),(int)mxGetScalar(prhs[6]),o);
  plhs[0]=mxCreateDoubleMatrix(19,1,mxREAL);for(int i=0;i<19;i++)mxGetPr(plhs[0])[i]=o[i];return;
 }
 if(!strcmp(op,"scan")){
  if(nrhs!=2||nlhs)mexErrMsgIdAndTxt("nativeV5:input","scan requires [x,y,yaw,time]");vector(prhs[1],4,0);const double*x=mxGetPr(prhs[1]);alignmentRequestScan(x[0],x[1],x[2],x[3]);return;
 }
 if(!strcmp(op,"diagnostics")){
  if(nrhs!=1||nlhs!=1)mexErrMsgIdAndTxt("nativeV5:input","diagnostics requires one output");float o[25];alignmentDiagnostics(o);plhs[0]=mxCreateDoubleMatrix(25,1,mxREAL);for(int i=0;i<25;i++)mxGetPr(plhs[0])[i]=o[i];return;
 }
 mexErrMsgIdAndTxt("nativeV5:input","Unknown operation");
}
