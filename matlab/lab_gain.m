function K=lab_gain(s)
% Returns a 1-by-4 continuous-time LQR gain for total horizontal force in newtons.
% State order is position [m], velocity [m/s], lean [rad], lean rate [rad/s].
% The Hamiltonian stable subspace solves the Riccati equation without lqr().
% Continuous LQR gain used by the existing sampled-current implementation.
% rover_plant gives the LINEAR upright model A,B, while rover_setup
% supplied the cost weights Q,R. LQR chooses K in F=-K*(x-x_ref).
% A nonlinear simulation later checks K under actuator limits.
p=rover_plant(s);A=p.A;B=p.B;
% The stable eigenvectors partition into state and costate blocks. Their ratio
% gives P; symmetrization removes small numerical asymmetry before computing K.
H=[A -B*(s.R\B');-s.Q -A'];[V,E]=eig(H);
idx=real(diag(E))<0;assert(nnz(idx)==4,'Invalid stable subspace.');
V=V(:,idx);P=real(V(5:8,:)/V(1:4,:));P=(P+P')/2;
K=s.R\(B'*P);
% Check both the Riccati residual and nominal continuous closed-loop poles.
% Neither check alone proves sampled, delayed, saturated hardware will balance.
res=A'*P+P*A-P*B*(s.R\B')*P+s.Q;
assert(norm(res,'fro')<1e-6*max(1,norm(s.Q,'fro')),'Riccati residual.');
assert(all(real(eig(A-B*K))<0),'Unstable nominal design.');
end
