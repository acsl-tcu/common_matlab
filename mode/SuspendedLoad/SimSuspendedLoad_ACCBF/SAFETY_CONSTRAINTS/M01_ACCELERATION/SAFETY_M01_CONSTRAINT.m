function [A,b,h,dh,C,d]=SAFETY_M01_CONSTRAINT(x,p,c,o,gamma)
% A*u>=b。公称arctan型CBF。
[A,b,h,dh,C,d]=SAFETY_AFFINE_SECOND_ORDER(1,x,p,c,o,gamma);
% 診断はM01専用。明示的に有効化した場合のみ実行する。
if nargout==2
 try, TEST_M01_FAST_ATTITUDE('observe',x,p,c,o,gamma,A,b); catch ME
  fprintf('M01 diagnostic error: %s\n',ME.message);
 end
end
end
