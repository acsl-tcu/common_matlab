function jet = ROMCBF_reference_eval(refOut,tau,H)
%#codegen
% 1周期内の参照ジェット。各4要素は[x,y,z,yaw]の0～6階。
% 6次多項式として整合させる。次周期との連続性は要求しない。
assert(tau>=0 && tau<=H);
a=reshape(refOut,4,7);b=zeros(4,7);
for j=0:6
    scale=1;
    for k=j:6
        if k>j,scale=scale*tau/(k-j);end
        b(:,j+1)=b(:,j+1)+a(:,k+1)*scale;
    end
end
jet=b(:);
end
