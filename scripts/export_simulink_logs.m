% export_simulink_logs.m  --  run Attitude_Model_Matlab2022a_JS.slx and dump the signals needed to
% validate the C++ mission computer.  Run from the folder that contains the .slx and Inputs.m.
%
% NOTE: written from the model structure (block names / port numbers read from the .slx XML) but NOT
% executed against MATLAB by the author -- if a block lookup fails, the message says which one.
clear; clc;
run('Inputs.m');
mdl = 'Attitude_Model_Matlab2022a_JS';
load_system(mdl);
set_param(mdl, 'StopTime', '200', 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

nm = @(b) strtrim(regexprep(get_param(b, 'Name'), '\s+', ' '));
subs = find_system(mdl, 'SearchDepth', 1, 'BlockType', 'SubSystem');
names = cellfun(nm, subs, 'UniformOutput', false);
pick = @(n) subs{find(strcmp(names, n), 1)};

dyn = pick('Dynamics'); nav = pick('Navigation'); lqr = pick('LQR Controller');
log = @(h, n) set_param(h, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', n);
ph = get_param(dyn, 'PortHandles'); log(ph.Outport(1), 'q_true'); log(ph.Outport(2), 'w_true');
ph = get_param(nav, 'PortHandles'); log(ph.Outport(1), 'q_meas'); log(ph.Outport(2), 'w_meas');
ph = get_param(lqr, 'PortHandles'); log(ph.Outport(1), 'tau');
nz = find_system(nav, 'SearchDepth', 1, 'Name', 'omega_noise');
ph = get_param(nz{1}, 'PortHandles'); log(ph.Outport(1), 'noise');

out = sim(mdl);
L = out.logsout;
get = @(n) local_get(L.getElement(n).Values);
[t, q]  = get('q_true');  [~, w]  = get('w_true');
[tm, mq] = get('q_meas'); [~, mw] = get('w_meas');
[tt, tau] = get('tau');   [tn, nzv] = get('noise');

% put everything on the q_true time vector (zero-order hold for held signals)
rs = @(tt_, x) interp1(tt_, x, t, 'previous', 'extrap');
T = table(t, q(:,1), q(:,2), q(:,3), q(:,4), w(:,1), w(:,2), w(:,3), ...
    rs(tm, mq(:,1)), rs(tm, mq(:,2)), rs(tm, mq(:,3)), rs(tm, mq(:,4)), ...
    rs(tm, mw(:,1)), rs(tm, mw(:,2)), rs(tm, mw(:,3)), ...
    rs(tt, tau(:,1)), rs(tt, tau(:,2)), rs(tt, tau(:,3)), ...
    rs(tn, nzv(:,1)), rs(tn, nzv(:,2)), rs(tn, nzv(:,3)), ...
    'VariableNames', {'t','qx','qy','qz','qw','wx','wy','wz','mqx','mqy','mqz','mqw','mwx','mwy','mwz','tx','ty','tz','n1','n2','n3'});
writetable(T, 'simulink_log.csv');
fprintf('wrote simulink_log.csv (%d rows)\n', height(T));

function [t, d] = local_get(ts)
    t = ts.Time(:);
    d = squeeze(ts.Data);
    if size(d, 1) ~= numel(t), d = d.'; end
end
