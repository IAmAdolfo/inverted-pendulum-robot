/* Minimal compatibility layer for the host tests; it is not the MATLAB API.
   Never include this header in STM32 or a real MATLAB MEX build. */
/* Native self-test shim only. Never put this folder on MATLAB/STM32 paths. */
#ifndef NATIVE_MEX_SHIM_H
#define NATIVE_MEX_SHIM_H
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
typedef size_t mwSize;
typedef struct {double *values;size_t size;} mxArray;
#define mxREAL 0
static void mexErrMsgIdAndTxt(const char *id,const char *fmt,...) {
    va_list a;fprintf(stderr,"%s: ",id);va_start(a,fmt);vfprintf(stderr,fmt,a);va_end(a);exit(1);
}
#define mexPrintf printf
static int mxIsDouble(const mxArray *a){return a!=NULL;}
static int mxIsComplex(const mxArray *a){(void)a;return 0;}
static size_t mxGetNumberOfElements(const mxArray *a){return a->size;}
static double *mxGetPr(const mxArray *a){return a->values;}
static double mxGetScalar(const mxArray *a){return a->values[0];}
static mxArray *mxCreateDoubleMatrix(int rows,int cols,int real) {
    (void)real;mxArray *a=calloc(1,sizeof(*a));if(!a)exit(2);
    a->size=(size_t)rows*cols;a->values=calloc(a->size,sizeof(double));if(!a->values)exit(2);return a;
}
#endif
