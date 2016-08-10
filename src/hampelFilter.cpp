#include "mex.h"
//#include <windows.h>
#include <iostream>
#include <vector>
#include <algorithm>
#include <limits>
#include <stdio.h>
#include <math.h>
using namespace std;



static void usage(){
	mexErrMsgTxt( "Usage: [y,inds,y0,s0]=hampelFilter( y, dx, t );\ny=data to filter (double), dx=window size (integer/number of points), t=tolerance factor (double)" );
}

bool hasFractionalPart( double y ){
  double x, n; bool res=true;
  x = modf( y, &n ); // splits a floating-point value into fractional and integer parts  

  if ( fabs(x) < numeric_limits<double>::epsilon() ){
    // no floating part
	res=false;
  }
  return res;

}

double median( double *y, int start, int stop, bool print=false){

	const int size=stop-start+1;
	vector<double> v;// = new double[size];//( y+start, y+start+stop );
	for(int i=0;i<size;i++){
		v.push_back(y[i+start]);
	}
	sort(v.begin(),v.end());		
	double M;
	if(size%2!=0){   // Uneven
		M   = v[(size-1)/2];
	}else{            //Even
		M   = (v[(size/2)]+v[(size/2)-1])/2;
	}	
	if(print){
		for(int i=0;i<size;i++){
			mexPrintf("%.3f, ",v[i]);
		}
		mexPrintf("\nmedian size: %d, median: %.3f\n",size,M);
	}
	return M;
}

void mexFunction( int nlhs, mxArray *plhs[], int nrhs, const mxArray *prhs[] ){

        if ( nrhs == 0 ){
                usage();		
		}
        
        if ( nrhs !=3 ){
				usage();
                mexErrMsgTxt( "3 inputs expected" );
		}
        
        if ( nlhs>4 ){
				usage();
                mexErrMsgTxt( "1-4 outputs expected" );
		}
            
        if ( mxGetClassID(prhs[0]) != mxDOUBLE_CLASS ){
			mexErrMsgTxt( "Input must be double" );
		}
		if ( mxGetClassID(prhs[2]) != mxDOUBLE_CLASS ){
			mexErrMsgTxt( "Input must be double" );
		}
        
        for ( int i=1; i<2; i++ ) {
                if ( mxGetNumberOfElements(prhs[i]) != 1 ) {
                        mexErrMsgTxt( "Size of inputs 2 and 3 must be 1" );
				}
        }
		const mwSize *dims;	
		dims = mxGetDimensions(prhs[0]);
		int m=dims[0];int n=dims[1];
		if ( m>1 && n>1 ){
			mexErrMsgTxt( "Input 1 must be an 1xn or nx1 array" );
		}		

        
             		
		double *y = mxGetPr(prhs[0]);
		double *dxIn = mxGetPr( prhs[1] );
		if( hasFractionalPart( dxIn[0] ) ){
			mexErrMsgTxt( "Windows size dx must be an integer" );
		}
		int dx=(int)dxIn[0];
		double *t = mxGetPr( prhs[2] );
		//mexPrintf("DX: %d, t: %.3f\n",dx,t[0]);			
		
				
		plhs[0] =  mxCreateDoubleMatrix( m, n, mxREAL );
		double *yout; yout = mxGetPr( plhs[0] );		
		mxLogical *inds;
		double *S0; 
		double *y0; 
		//if (nlhs > 1) {
			plhs[1] =  mxCreateLogicalMatrix( m, n );
			inds = mxGetLogicals( plhs[1] );
		//}
		//if (nlhs > 2) {
			plhs[2] =  mxCreateDoubleMatrix( m, n, mxREAL );
			y0 = mxGetPr( plhs[2] );
		//}
		//if (nlhs > 1) {
			plhs[3] =  mxCreateDoubleMatrix( m, n, mxREAL );
			S0 = mxGetPr( plhs[3] );
		//}
		
        
		//mexPrintf("size of time series: %d\n",m);
		int m2=m*n;
		for(int i=0;i<m2;i++){
			//mexPrintf("y[%d]: %.4f\n",i,y[i]);			
			
			int start=i-dx;
			if(start<0){
				start=0;
			}
			int stop=i+dx;
			if(stop>=m2){
				stop=m2-1;
			}
			int size=stop-start+1;									
			y0[i] = median(y,start,stop,false); //median for window						
			//mexPrintf("\ni: %d, start: %d, stop: %d, y0[%d]: %.3f\n",i,start,stop,i,y0[i]);
			int k=0;
			double *v2 = new double[size];
			for(int j=start;j<=stop;j++){
				//mexPrintf("j: %d",j);
				//Calculate Local Scale of Natural Variation
				v2[k]=fabs(y[j]-y0[i]);
				k++;
			}			
			double M = median( v2, 0, size-1);			
			delete [] v2;
			S0[i]  = 1.4826*M;
			//mexPrintf("M[%d]: %.10f\n",i,M);
			
			bool isOutLier = fabs( y[i]-y0[i] ) > t[0]*S0[i];
			//mexPrintf("%.3f > %.3f\n",fabs( y[i]-y0[i] ),t[0]*S0[i]);
			
			
			inds[i]=isOutLier;			
			
			if( isOutLier ){
				//outlier
				//mexPrintf("Outlier detected at index %d! Value: %.3f\n",i,y[i]);
				yout[i] = y0[i];
			}else{
				yout[i] = y[i];
			}						
		}				
}

