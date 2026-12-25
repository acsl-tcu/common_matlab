#pragma once
// 物理パラメータはすべて実行時引数。認証状態の構築はFlight初期化。
extern "C" int romcbf168(const double*,const double*,const double*,const double*,const double*,const double*,const double*,const double*,const double*,int,const double*,const double*,const double*,int,double*,double*,double*,double*,double*);
extern "C" int plan168(const double*,const double*,const double*,const double*,const double*,int,const double*,int,double*,double*,double*,double*);
extern "C" int realize168(const double*,const double*,const double*,const double*,const double*,const double*,const double*,double*,double*);
extern "C" int graphstep168(const double*,const double*,const double*,const double*,const double*,const double*,const double*,const double*,int,const double*,const double*,const double*,int,double*,double*,double*,double*);
