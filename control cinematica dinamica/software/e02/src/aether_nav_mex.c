#include "mex.h"
#include "aether_nav.h"

void mexFunction(int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[])
{
    if (nlhs!=1 || nrhs!=2 || !mxIsDouble(prhs[0]) || mxIsComplex(prhs[0])
        || mxGetNumberOfElements(prhs[0])!=AETHER_NSTATE || !mxIsDouble(prhs[1])
        || mxIsComplex(prhs[1]) || mxGetNumberOfElements(prhs[1])!=AETHER_NINPUT) {
        mexErrMsgIdAndTxt("AETHER:nav:Entrada","Se requieren vectores double de 8 y 16 elementos.");
    }
    plhs[0]=mxCreateDoubleMatrix(AETHER_NOUTPUT,1,mxREAL);
    aether_nav(mxGetPr(prhs[0]),mxGetPr(prhs[1]),mxGetPr(plhs[0]));
}
