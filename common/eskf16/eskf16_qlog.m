function phi = eskf16_qlog(q)
% unit quaternion -> rotation vector (shortest)
if q(1) < 0, q = -q; end
nv = norm(q(2:4));
if nv < 1e-12, phi = 2*q(2:4);
else,          phi = 2*atan2(nv, q(1))*q(2:4)/nv;
end
end
