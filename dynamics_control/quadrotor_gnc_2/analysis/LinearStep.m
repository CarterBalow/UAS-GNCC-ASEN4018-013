function y = LinearStep(num, den, t)
% LinearStep - Exact unit-step response of num(s)/den(s) on a uniform time
% grid t (no toolboxes): controllable canonical form + zero-order-hold
% discretization through the augmented matrix exponential.
den = den(:)'; num = num(:)';
num = num / den(1);  den = den / den(1);
n = numel(den) - 1;
num = [zeros(1, n + 1 - numel(num)), num];
d0 = num(1);                          % direct feedthrough
c  = num(2:end) - d0*den(2:end);
A = [zeros(n-1,1) eye(n-1); -fliplr(den(2:end))];
B = [zeros(n-1,1); 1];
C = fliplr(c);
dt = t(2) - t(1);
E = expm([A B; zeros(1, n+1)] * dt);
Phi = E(1:n, 1:n);  Gam = E(1:n, end);
x = zeros(n,1);  y = zeros(size(t));
for k = 1:numel(t)
    y(k) = C*x + d0;
    x = Phi*x + Gam;
end
end
