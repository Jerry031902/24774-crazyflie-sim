/* Tiny numeric call adapter, not a MATLAB runtime. Reuses the audited MEX C
 * controller implementation unchanged for reset/trim/step operations only. */
#ifndef LOADED_NUMERIC_MEX_SHIM
#define LOADED_NUMERIC_MEX_SHIM
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <stddef.h>
typedef size_t mwSize;
typedef struct mxArray {int kind,owned;size_t n;double *data;char *text;} mxArray;
#define mxREAL 0
void loaded_mex_fail(const char *id,const char *format,...);
#define mexErrMsgIdAndTxt loaded_mex_fail
static int mxIsDouble(const mxArray*a){return a->kind==0;}
static int mxIsChar(const mxArray*a){return a->kind==1;}
static int mxIsComplex(const mxArray*a){(void)a;return 0;}
#define mxIsFinite isfinite
static size_t mxGetNumberOfElements(const mxArray*a){return a->n;}
static double *mxGetPr(const mxArray*a){return a->data;}
static double mxGetScalar(const mxArray*a){return a->data[0];}
static int mxGetString(const mxArray*a,char*out,size_t n){if(!a->text||strlen(a->text)>=n)return 1;strcpy(out,a->text);return 0;}
static mxArray*mxCreateDoubleMatrix(size_t m,size_t n,int type){(void)type;mxArray*a=calloc(1,sizeof(*a));a->n=m*n;a->owned=1;a->data=calloc(a->n,sizeof(double));return a;}
static mxArray*mxCreateDoubleScalar(double v){mxArray*a=mxCreateDoubleMatrix(1,1,0);a->data[0]=v;return a;}
static mxArray*mxCreateString(const char*s){mxArray*a=calloc(1,sizeof(*a));a->kind=1;a->owned=1;a->text=malloc(strlen(s)+1);strcpy(a->text,s);return a;}
static void mxDestroyArray(mxArray*a){if(a->owned){free(a->data);free(a->text);}free(a);}
static mxArray*mxCreateStructMatrix(size_t m,size_t n,int count,const char**names){(void)m;(void)n;(void)count;(void)names;mxArray*a=calloc(1,sizeof(*a));a->kind=2;return a;}
static void mxSetField(mxArray*a,size_t n,const char*name,mxArray*v){(void)a;(void)n;(void)name;mxDestroyArray(v);}
#endif
