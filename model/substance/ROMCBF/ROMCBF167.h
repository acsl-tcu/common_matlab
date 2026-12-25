#pragma once
// C ABI: 入出力は固定長double配列。行列はC行優先。最大障害物部品64。
extern "C" int romcbf167(const double* theta,const double* P,const double* gains,const double* x,const double* hx,const double* ref,const double* e,const double* mass,const double* obs,int n,const double* band,const double* mem,const double* previous,const double* previous_x,int confirmed,int mode,double* outref,double* outu,double* outmass,double* outmem,double* diag);
extern "C" void hlc_eval167(const double*,const double*,const double*,const double*,const double*,const double*,const double*,double,double*);
