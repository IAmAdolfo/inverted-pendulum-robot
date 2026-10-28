/* Native executable entry point reusing the no-argument MEX self-test path.
   The shim below replaces MATLAB types only for this PC build. */
#include "mex.h"
void mexFunction(int,mxArray **,int,const mxArray **);
int main(void){mexFunction(0,NULL,0,NULL);puts("Native host self-tests complete. No ARM build or hardware test.");return 0;}
