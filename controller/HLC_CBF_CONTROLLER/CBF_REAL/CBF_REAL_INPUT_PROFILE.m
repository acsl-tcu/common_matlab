function varargout=CBF_REAL_INPUT_PROFILE(action,varargin)
% Common physical input polynomial in elapsed SI time s in [0,dt].
% No constraints or CBF IDs. Future nonpolynomial/state-dependent methods
% can supply their own evaluator through the lifecycle contract.
switch char(action)
case {'zoh','polynomial'}
    H=varargin{2};validateattributes(H,{'numeric'},{'scalar','real','finite','positive'});
    if strcmp(action,'zoh')
        u=varargin{1};validateattributes(u,{'numeric'},{'vector','numel',4,'real','finite'});
        C=[double(u(:)),zeros(4,2)];kind='ZOH';
    else
        C=double(varargin{1});validateattributes(C,{'numeric'},{'size',[4,3],'real','finite'});kind='POLYNOMIAL_2';
    end
    varargout={struct('kind',kind,'dt',double(H),'coeff',C)};
case 'eval'
    p=varargin{1};s=varargin{2};varargout={p.coeff*[1;s;s*s]};
case 'bounds'
    p=varargin{1};H=p.dt;C=p.coeff;
    a=C(:,1);b=C*[1;H;H^2];lo=min(a,b);hi=max(a,b);
    for j=1:4
        if C(j,3)~=0
            t=-C(j,2)/(2*C(j,3));
            if t>0&&t<H,v=C(j,:)*[1;t;t*t];lo(j)=min(lo(j),v);hi(j)=max(hi(j),v);end
        end
    end
    varargout={lo,hi};
otherwise,error('CBFReal:ProfileAction','Unknown profile action');
end
end
