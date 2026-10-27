function K=lab_gain(s)
% Continuous LQR gain used by the existing sampled-current implementation.
p=rover_plant(s);A=p.A;B=p.B;
H=[A -B*(s.R\B');-s.Q -A'];[V,E]=eig(H);
idx=real(diag(E))<0;assert(nnz(idx)==4,'Invalid stable subspace.');
V=V(:,idx);P=real(V(5:8,:)/V(1:4,:));P=(P+P')/2;
K=s.R\(B'*P);
res=A'*P+P*A-P*B*(s.R\B')*P+s.Q;
assert(norm(res,'fro')<1e-6*max(1,norm(s.Q,'fro')),'Riccati residual.');
assert(all(real(eig(A-B*K))<0),'Unstable nominal design.');
end
