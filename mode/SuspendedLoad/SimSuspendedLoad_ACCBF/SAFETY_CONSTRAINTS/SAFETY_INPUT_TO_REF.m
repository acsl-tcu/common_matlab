function [r,info]=SAFETY_INPUT_TO_REF(mode,u,r0,varargin)
% M01/M02は z,p,K,rawHLC[,tol] を追加指定。
r=r0(:);info=struct('Implemented',false,'Success',false,'Message','逆変換未設計');
if ismember(mode,[4 6]),r=u(:);info.Implemented=true;info.Success=true;info.Message='恒等変換';
elseif mode==0,[r,info]=SAFETY_M00_INVERSE(u,r0,varargin{:});
elseif mode==5,[r,info]=SAFETY_M05_INVERSE(u,r0,varargin{:});
elseif mode==3,[r,info]=SAFETY_M03_INVERSE(u,r0,varargin{:});
elseif ismember(mode,[1 2]),[r,info]=SAFETY_INVERSE_TRANSLATION(mode,u,r0,varargin{:});end
end
