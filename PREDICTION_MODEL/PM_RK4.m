function y=PM_RK4(fun,x,h)
% 入力保持区間の数値積分。
a=fun(x); b=fun(x+h*a/2); c=fun(x+h*b/2); d=fun(x+h*c); y=x+h*(a+2*b+2*c+d)/6;
end
