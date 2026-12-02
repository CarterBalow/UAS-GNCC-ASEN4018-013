function qc = eskf16_qconj(q)
qc = [q(1); -q(2:4)];
end
