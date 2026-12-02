function T = ReadInnerLoopPoles(this_dir, design)
% ReadInnerLoopPoles - Read the inner-loop time constants straight out of
% the controller files, so the outer-loop design always matches them.
%   'bodytilt'  -> T1, T2, T3 from control/ClosedLoopController.m
%                  (roll/pitch PID pole placement)
%   'thrustvec' -> Tg1, Tg2, Tg3 from control/TiltServo.m
%                  (prop-tilt servo I-PD pole placement)
switch design
    case 'bodytilt',  f = 'ClosedLoopController.m'; names = {'T1', 'T2', 'T3'};
    case 'thrustvec', f = 'TiltServo.m';            names = {'Tg1', 'Tg2', 'Tg3'};
end
src = fileread(fullfile(this_dir, 'control', f));
T = zeros(1,3);
for i = 1:3
    tok = regexp(src, ['(?<![\w.])' names{i} '\s*=\s*([0-9.eE+-]+)\s*;'], 'tokens', 'once');
    if isempty(tok)
        error('ReadInnerLoopPoles: could not find "%s = ...;" in control/%s', names{i}, f);
    end
    T(i) = str2double(tok{1});
end
end
