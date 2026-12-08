function [u, feasible, cost] = project_polytope_2d(z, A, b, tol)
%PROJECT_POLYTOPE_2D Exact Euclidean projection onto a bounded 2-D polytope.
% An optimum is the unconstrained point, a feasible edge projection, or a
% vertex. Enumerate all three; no Optimization Toolbox or safety slack.
if nargin < 4, tol = 1e-9; end
z=z(:); b=b(:); u=z; feasible=false; cost=Inf;
assert(numel(z)==2 && size(A,2)==2 && size(A,1)==numel(b));
if any(~isfinite([z;A(:);b])), return; end
scale=vecnorm(A,2,2); flat=scale<1e-12;
if any(b(flat)<-tol), return; end
A=A(~flat,:)./scale(~flat); b=b(~flat)./scale(~flat);
if all(A*z<=b+tol), feasible=true; cost=0; return; end
edges=z'+(b-A*z).*A;
n=numel(b); [i,j]=find(triu(true(n),1));
det=A(i,1).*A(j,2)-A(i,2).*A(j,1); good=abs(det)>1e-11;
i=i(good); j=j(good); det=det(good);
vertices=[(b(i).*A(j,2)-b(j).*A(i,2))./det, ...
          (A(i,1).*b(j)-A(j,1).*b(i))./det];
points=[edges;vertices];
valid=all(A*points'<=b+tol,1);
if ~any(valid), return; end
points=points(valid,:); costs=sum((points-z').^2,2);
[cost,k]=min(costs); u=points(k,:)'; feasible=true;
end
