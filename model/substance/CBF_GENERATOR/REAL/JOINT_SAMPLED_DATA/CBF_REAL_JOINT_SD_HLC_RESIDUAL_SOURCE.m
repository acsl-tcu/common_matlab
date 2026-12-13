function [r,jet,v,vs]=CBF_REAL_JOINT_SD_HLC_RESIDUAL_SOURCE(x,u,p,H,rr,F,F2,F4) %#ok<INUSD>
% Generated-style fixed derivative evaluator, one or multiple input columns.
[P,Q,y1,y2]=d1ResidualJet(x,u,p); %#ok<ASGLU>
N=size(u,2);D=reshape(P,3,7,N);jet=reshape(D(3,3:7,:),5,N)-rr(3,3:7)';
v=[jet(1,:);reshape(D(1:2,7,:),2,N)-rr(1:2,7);y2-rr(4,3)];
vs=[F2*(rr(1,1:6)'-reshape(D(1,1:6,:),6,N));F2*(rr(2,1:6)'-reshape(D(2,1:6,:),6,N));F4*(rr(4,1:2)'-[repmat(x(6),1,N);y1])];
r=[v(1,:)-F*(rr(3,1:2)'-x([15 18]));v(2:4,:)-vs];
end

function [P,Q,y1,y2]=d1ResidualJet(x,u,p)
% EMITTED finite derivative DAG: Leibniz coefficients expanded offline.
% Physical-time derivatives, no numerical differentiation in time.
% u may be 4 x N (batch input sensitivity); nonconjugate operations.
N=size(u,2);T=u(1,:);R=d1ResidualRotation(x(4:6));w0=repmat(x(10:12),1,N);l0=repmat(x(22:24),1,N);q0=repmat(x(19:21),1,N);
mu=p.m*p.L;M=p.m+p.ml;
r01=repmat(R(:,1),1,N);e1=zeros(3,1);e1(1)=1;
r02=repmat(R(:,2),1,N);e2=zeros(3,1);e2(2)=1;
r03=repmat(R(:,3),1,N);e3=zeros(3,1);e3(3)=1;
w1=(u(2:4,:)-(d1ResidualCross(w0,p.J.*w0)))./p.J;
w2=(-(d1ResidualCross(w0,p.J.*w1)+d1ResidualCross(w1,p.J.*w0)))./p.J;
w3=(-(d1ResidualCross(w0,p.J.*w2)+2*d1ResidualCross(w1,p.J.*w1)+d1ResidualCross(w2,p.J.*w0)))./p.J;
r11=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w0,e1));
r12=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w0,e2));
r13=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w0,e3));
r21=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w1,e1))+d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w0,e1));
r22=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w1,e2))+d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w0,e2));
r23=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w1,e3))+d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w0,e3));
r31=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w2,e1))+2*d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w1,e1))+d1ResidualRotMul(r21,r22,r23,d1ResidualCross(w0,e1));
r32=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w2,e2))+2*d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w1,e2))+d1ResidualRotMul(r21,r22,r23,d1ResidualCross(w0,e2));
r33=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w2,e3))+2*d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w1,e3))+d1ResidualRotMul(r21,r22,r23,d1ResidualCross(w0,e3));
r41=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w3,e1))+3*d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w2,e1))+3*d1ResidualRotMul(r21,r22,r23,d1ResidualCross(w1,e1))+d1ResidualRotMul(r31,r32,r33,d1ResidualCross(w0,e1));
r42=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w3,e2))+3*d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w2,e2))+3*d1ResidualRotMul(r21,r22,r23,d1ResidualCross(w1,e2))+d1ResidualRotMul(r31,r32,r33,d1ResidualCross(w0,e2));
r43=d1ResidualRotMul(r01,r02,r03,d1ResidualCross(w3,e3))+3*d1ResidualRotMul(r11,r12,r13,d1ResidualCross(w2,e3))+3*d1ResidualRotMul(r21,r22,r23,d1ResidualCross(w1,e3))+d1ResidualRotMul(r31,r32,r33,d1ResidualCross(w0,e3));
q1=d1ResidualCross(l0,q0);
l1=-(T/mu).*(d1ResidualCross(q0,r03));
q2=d1ResidualCross(l0,q1)+d1ResidualCross(l1,q0);
l2=-(T/mu).*(d1ResidualCross(q0,r13)+d1ResidualCross(q1,r03));
q3=d1ResidualCross(l0,q2)+2*d1ResidualCross(l1,q1)+d1ResidualCross(l2,q0);
l3=-(T/mu).*(d1ResidualCross(q0,r23)+2*d1ResidualCross(q1,r13)+d1ResidualCross(q2,r03));
q4=d1ResidualCross(l0,q3)+3*d1ResidualCross(l1,q2)+3*d1ResidualCross(l2,q1)+d1ResidualCross(l3,q0);
l4=-(T/mu).*(d1ResidualCross(q0,r33)+3*d1ResidualCross(q1,r23)+3*d1ResidualCross(q2,r13)+d1ResidualCross(q3,r03));
q5=d1ResidualCross(l0,q4)+4*d1ResidualCross(l1,q3)+6*d1ResidualCross(l2,q2)+4*d1ResidualCross(l3,q1)+d1ResidualCross(l4,q0);
c0=(T.*(d1ResidualDot(q0,r03))-mu*(d1ResidualDot(q1,q1)))/M;
p2=q0.*c0-[0;0;p.g];
c1=(T.*(d1ResidualDot(q0,r13)+d1ResidualDot(q1,r03))-mu*(d1ResidualDot(q1,q2)+d1ResidualDot(q2,q1)))/M;
p3=q0.*c1+q1.*c0;
c2=(T.*(d1ResidualDot(q0,r23)+2*d1ResidualDot(q1,r13)+d1ResidualDot(q2,r03))-mu*(d1ResidualDot(q1,q3)+2*d1ResidualDot(q2,q2)+d1ResidualDot(q3,q1)))/M;
p4=q0.*c2+2*q1.*c1+q2.*c0;
c3=(T.*(d1ResidualDot(q0,r33)+3*d1ResidualDot(q1,r23)+3*d1ResidualDot(q2,r13)+d1ResidualDot(q3,r03))-mu*(d1ResidualDot(q1,q4)+3*d1ResidualDot(q2,q3)+3*d1ResidualDot(q3,q2)+d1ResidualDot(q4,q1)))/M;
p5=q0.*c3+3*q1.*c2+3*q2.*c1+q3.*c0;
c4=(T.*(d1ResidualDot(q0,r43)+4*d1ResidualDot(q1,r33)+6*d1ResidualDot(q2,r23)+4*d1ResidualDot(q3,r13)+d1ResidualDot(q4,r03))-mu*(d1ResidualDot(q1,q5)+4*d1ResidualDot(q2,q4)+6*d1ResidualDot(q3,q3)+4*d1ResidualDot(q4,q2)+d1ResidualDot(q5,q1)))/M;
p6=q0.*c4+4*q1.*c3+6*q2.*c2+4*q3.*c1+q4.*c0;
a=r01(1,:);b=r01(2,:);a1=r11(1,:);b1=r11(2,:);a2=r21(1,:);b2=r21(2,:);d=a.^2+b.^2;
y1=(a.*b1-b.*a1)./d;y2=(a.*b2-b.*a2)./d-(a.*b1-b.*a1).*2.*(a.*a1+b.*b1)./d.^2;
P=cat(2,reshape(repmat(x(13:15),1,N),3,1,N),reshape(repmat(x(16:18),1,N),3,1,N),reshape(p2,3,1,N),reshape(p3,3,1,N),reshape(p4,3,1,N),reshape(p5,3,1,N),reshape(p6,3,1,N));
Q=cat(2,reshape(q0,3,1,N),reshape(q1,3,1,N),reshape(q2,3,1,N),reshape(q3,3,1,N),reshape(q4,3,1,N),reshape(q5,3,1,N));
end

function z=d1ResidualCross(a,b)
z=[a(2,:).*b(3,:)-a(3,:).*b(2,:);a(3,:).*b(1,:)-a(1,:).*b(3,:);a(1,:).*b(2,:)-a(2,:).*b(1,:)];
end

function z=d1ResidualDot(a,b)
z=sum(a.*b,1);
end

function z=d1ResidualRotMul(a,b,c,v)
z=a.*v(1,:)+b.*v(2,:)+c.*v(3,:);
end

function R=d1ResidualRotation(e)
a=e(1);b=e(2);c=e(3);R=[cos(c),-sin(c),0;sin(c),cos(c),0;0,0,1]*[cos(b),0,sin(b);0,1,0;-sin(b),0,cos(b)]*[1,0,0;0,cos(a),-sin(a);0,sin(a),cos(a)];
end


