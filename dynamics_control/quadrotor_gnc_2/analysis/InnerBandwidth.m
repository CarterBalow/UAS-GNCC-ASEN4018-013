function w = InnerBandwidth(Ng, Dg)
% -3 dB bandwidth of G = Ng/Dg (normalized to its DC gain)
wv = logspace(-3, 3, 4000);
G = abs(polyval(Ng, 1i*wv) ./ polyval(Dg, 1i*wv));
G = G / abs(polyval(Ng, 0) / polyval(Dg, 0));
i = find(G < 1/sqrt(2), 1, 'first');
if isempty(i), w = wv(end); else, w = wv(i); end
end
