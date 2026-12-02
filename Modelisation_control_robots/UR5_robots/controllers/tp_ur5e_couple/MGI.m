function [theta_ref,ok] = MGI(P_ref,R_ref,theta_initial,Ltcp)
% MGI numerique par moindres carres amortis.
% R_ref = [] : position seule, orientation libre.
% R_ref = matrice 3x3 : position et orientation imposees.
if nargin < 4, Ltcp = 0.18; end
q = theta_initial(:);
h = 1e-6; lambda = 0.005; L = 0.2;
qmax = [2*pi;2*pi;pi;2*pi;2*pi;2*pi];
for k = 1:150
    [P,T] = MGD(q,Ltcp);
    eP = P_ref(:)-P;
    if isempty(R_ref)
        e = eP;
        if norm(eP)<1e-5, break; end
    else
        eR = R_ref-T(1:3,1:3);
        e = [eP;L*eR(:)];
        if norm(eP)<1e-5 && norm(eR,'fro')<1e-4, break; end
    end
    J = zeros(numel(e),6);
    for i = 1:6
        dq = zeros(6,1); dq(i) = h;
        [Pa,Ta] = MGD(q+dq,Ltcp);
        [Pb,Tb] = MGD(q-dq,Ltcp);
        Jp = (Pa-Pb)/(2*h);
        if isempty(R_ref)
            J(:,i) = Jp;
        else
            dR = (Ta(1:3,1:3)-Tb(1:3,1:3))/(2*h);
            J(:,i) = [Jp;L*dR(:)];
        end
    end
    dq = (J'*J+lambda^2*eye(6))\(J'*e);
    if norm(dq)>0.1, dq = 0.1*dq/norm(dq); end
    q = min(max(q+dq,-qmax),qmax);
end
theta_ref = q;
[P,T] = MGD(q,Ltcp);
ok = norm(P_ref(:)-P)<1e-5 && all(isfinite(q));
if ~isempty(R_ref)
    ok = ok && norm(R_ref-T(1:3,1:3),'fro')<1e-4;
end
end
