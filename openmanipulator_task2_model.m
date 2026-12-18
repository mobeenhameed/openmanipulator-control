function [p,J,w,g,dJ] = openmanipulator_task2_model(q)
% Analytical position, Jacobian, manipulability and gradient.
q = q(:);
a0=0.012; d1=0.0595; a1=0.024; d2=0.128; a2=0.124; le=0.12;
c=cos(q(1)); s=sin(q(1));
u=q(2)+q(3); v=u+q(4);
r=a1*cos(q(2))+d2*sin(q(2))+a2*cos(u)+le*cos(v);
h=-a1*sin(q(2))+d2*cos(q(2))-a2*sin(u)-le*sin(v);
dr=[h; -a2*sin(u)-le*sin(v); -le*sin(v)];
dh=[-r; -a2*cos(u)-le*cos(v); -le*cos(v)];
p=[a0+c*r; s*r; d1+h];
% velocity equations:
% rdot=dr'*qdot(2:4), hdot=dh'*qdot(2:4).
% pdot=[-s*r*qdot(1)+c*rdot; c*r*qdot(1)+s*rdot; hdot].
% collecting the coefficients of qdot gives the following J.
J=[-s*r,c*dr'; c*r,s*dr'; 0,dh'];
if nargout<3, return; end
M=J*J';
% singular values avoid cancellation in det(M) near singularities
sv=svd(J); w=prod(sv);
if nargout<4, return; end
if sv(end)<1e-9
    error('Task2:Singularity','Jacobian is near singular; gradient formula is undefined.');
end
% hessians of r and h, indexed by q2,q3,q4.
Hr=[-r,dh(2),dh(3); dh(2),dh(2),dh(3); dh(3),dh(3),dh(3)];
Hh=[-h,-dr(2),-dr(3); -dr(2),-dr(2),-dr(3); -dr(3),-dr(3),-dr(3)];
dJ=zeros(3,4,4);
dJ(:,:,1)=[-c*r,-s*dr'; -s*r,c*dr'; 0,zeros(1,3)];
for i=1:3
    dJ(:,:,i+1)=[-s*dr(i),c*Hr(:,i)'; ...
                 c*dr(i),s*Hr(:,i)'; 0,Hh(:,i)'];
end
g=zeros(4,1);
% From w=sqrt(det(M)), M=J*J':
% dw/dqi = (w/2)*trace(M\(dJi*J'+J*dJi'))
%        = w*trace(J'*(M\dJi))
for i=1:4
    g(i)=w*trace(J'*(M\dJ(:,:,i)));
end
end
