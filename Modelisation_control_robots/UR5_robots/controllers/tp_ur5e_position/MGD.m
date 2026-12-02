function [P,T] = MGD(theta,Ltcp)
% MGD : angles [rad] -> position TCP [m] et transformation 4x4.
% Ltcp : distance entre le support de l'outil et le centre de prise.
% Geometrie UR5e de Webots R2025a. Repere de la base.
if nargin < 2, Ltcp=0.18; end
A1=H('z',theta(1),[0;0;0.163]);
A2=H('y',theta(2)+1.570796,[0;0.138;0]);
A3=H('y',theta(3),[0;-0.131;0.425]);
A4=H('y',theta(4)+1.570796,[0;0;0.392]);
A5=H('z',theta(5),[0;0.127;0]);
A6=H('y',theta(6),[0;0;0.100]);
Aoutil=H('y',0,[0;0.100+Ltcp;0]);
T=A1*A2*A3*A4*A5*A6*Aoutil;
P=T(1:3,4);
end
function A=H(axe,a,p)
c=cos(a); s=sin(a);
if axe=='z', R=[c -s 0;s c 0;0 0 1];
else, R=[c 0 s;0 1 0;-s 0 c]; end
A=[R p;0 0 0 1];
end
