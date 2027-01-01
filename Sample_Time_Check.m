%% How much of the delay margin does the sample time use?
%
% Rule under test. A digital controller adds, on top of every other delay:
%   Ts/2          the output is held for a full sample (zero-order hold)
%   n_compute*Ts  n_compute = 1 if the output is written at the next tick,
%                 0 if it is written as soon as it is computed
% The loop is stable while
%   (0.5 + n_compute)*Ts + delay_other < Dm     (Dm = delay margin)
%
% The rule is compared with three things that don't use it:
%   1. the exact stability limit of the sampled loop (closed-loop poles)
%   2. the simulation of the sampled loop (Delay_Margin_Sampled.slx)
%   3. 300 random loops, to see how far it can be trusted
%
% Takes about 3 minutes.

clear; close all;
warning('off', 'Simulink:blocks:TDelayDirectThroughAutoSet'); % zero transport delay is fine here
s = tf('s');
G = 1/(s^2 + 0.5*s + 1);
C_V = {4*(2*s+1)/(0.2*s+1), 14*(s+1)/(0.1*s+1)};

%% 1. Rule vs exact stability limit

fprintf('\n1. Largest stable sample time (ms)\n');
fprintf('%4s %10s %12s %8s %8s %8s\n', 'C', 'n_compute', 'other (ms)', 'rule', 'exact', 'error');
cases = [];
for C_idx = 1:2
    L = C_V{C_idx}*G;
    [~, Pm, ~, wp] = margin(L);
    Dm = Pm*pi/180/wp;
    for n_compute = [1 0]
        for delay_other = [0 0.02 0.04]
            rule = (Dm - delay_other)/(0.5 + n_compute);
            exact = largest_stable_Ts(C_V{C_idx}, G, n_compute, delay_other, rule);
            fprintf('%4d %10d %12.0f %8.1f %8.1f %7.1f%%\n', C_idx, n_compute, ...
                delay_other*1e3, rule*1e3, exact*1e3, 100*(rule/exact - 1));
            cases(end+1, :) = [C_idx n_compute delay_other exact]; %#ok<SAGROW>
        end
    end
end

%% 2. Simulation just below and just above the exact limit
% The step is at t = 1 s. The oscillation has to shrink below the limit and
% grow above it. Growth = size of the error in the last quarter of the run
% divided by its size in the second quarter.

fprintf('\n2. Simulink, 2%% below and 2%% above the limit\n');
for k = 1:size(cases, 1)
    C_idx = cases(k, 1); n_compute = cases(k, 2); delay_other = cases(k, 3);
    growth = zeros(1, 2);
    for j = 1:2
        Ts = cases(k, 4)*(1 + 0.02*(2*j - 3));
        [t, y] = sim_sampled(C_V{C_idx}, G, Ts, n_compute, delay_other, 30);
        yss = dcgain(feedback(C_V{C_idx}*G, 1));
        growth(j) = max(abs(y(t > 23) - yss))/max(abs(y(t > 8 & t < 15) - yss));
    end
    fprintf('C%d n_compute %d other %2.0f ms: growth %5.2f below, %5.2f above -> %s\n', ...
        C_idx, n_compute, delay_other*1e3, growth, string(growth(1) < 1 && growth(2) > 1));
end

%% 3. Is the sampled loop the same as the continuous loop + 1.5*Ts of delay?

Ts_V = [0.01 0.05];
fprintf('\n3. Sampled loop vs continuous loop with 1.5*Ts of delay\n');
figure('Position', [100 100 900 600]);
for C_idx = 1:2
    L = C_V{C_idx}*G;
    [~, Pm, ~, wp] = margin(L);
    Dm = Pm*pi/180/wp;
    for Ts = Ts_V
        [t1, y1] = sim_sampled(C_V{C_idx}, G, Ts, 1, 0, 10);
        [t2, y2] = sim_continuous(C_V{C_idx}, G, 1.5*Ts, 10);
        % Exact phase margin left, from the sampled loop
        Ld = c2d(G, Ts, 'zoh')*c2d(C_V{C_idx}, Ts, 'tustin')*tf(1, [1 0], Ts);
        m = allmargin(Ld);
        [~, i] = min(abs(m.PMFrequency - wp));
        fprintf('C%d Ts %2.0f ms: phase margin left: rule %5.1f deg, exact %5.1f deg. ', ...
            C_idx, Ts*1e3, Pm*(1 - 1.5*Ts/Dm), m.PhaseMargin(i));
        fprintf('Peak y: sampled %.3f, continuous + delay %.3f\n', max(y1), max(y2));
    end
    subplot(2, 1, C_idx);
    plot(t1, y1, t2, y2, '--', 'LineWidth', 2); grid on;
    title(sprintf('Controller %d', C_idx)); set(gca, 'FontSize', 12);
    legend('Sampled loop, Ts = 50 ms', 'Continuous loop + 75 ms delay', 'Location', 'northwest');
    xlabel('Time (s)'); ylabel('Output');
    if C_idx == 1, ylim([0 2.5]); else, ylim([-2 6]); end
end

%% 4. How far can the rule be trusted? 300 random loops
% Plants: second order, integrator + lag, and two lags, with a PID (filtered
% derivative) from pidtune at a random crossover and phase margin. Each loop
% is sampled so that the rule says a fraction f of the delay margin is used.

rng(1);
N = 300; f_V = [0.1 0.25 0.5 0.75 0.9 1.1]; R = [];
for k = 1:N
    wn = 10^(2*rand - 1); z = 0.1 + 1.4*rand; a = 10^(2*rand - 1);
    switch mod(k, 3)
        case 0, P = wn^2/(s^2 + 2*z*wn*s + wn^2);
        case 1, P = wn/(s*(s/a + 1));
        case 2, P = 1/((s/wn + 1)*(s/a + 1));
    end
    C = pidtune(P, 'PIDF', wn*10^(1.2*rand - 0.2), pidtuneOptions('PhaseMargin', 30 + 40*rand));
    m = allmargin(C*P);
    if ~m.Stable || isempty(m.DelayMargin), continue, end
    [Dm, i] = min(m.DelayMargin);
    if ~isfinite(Dm) || Dm <= 0, continue, end
    for n_compute = 0:1
        for f = f_V
            Ts = f*Dm/(0.5 + n_compute);
            Ld = c2d(ss(P), Ts, 'zoh')*c2d(ss(tf(C)), Ts, 'tustin');
            if n_compute, Ld = Ld*ss(tf(1, [1 0], Ts)); end
            stable = max(abs(pole(feedback(Ld, 1)))) < 1;
            md = allmargin(Ld); left = NaN;
            if ~isempty(md.PhaseMargin), [~, j] = min(abs(md.PhaseMargin)); left = md.PhaseMargin(j); end
            R(end+1, :) = [n_compute f stable abs(left - m.PhaseMargin(i)*(1 - f)) m.PMFrequency(i)*Ts]; %#ok<SAGROW>
        end
    end
end
pct = @(e, p) interp1(linspace(0, 1, numel(e)), sort(e), p);

fprintf('\n4a. Random loops, by share of the delay margin used (rule: unstable above 1)\n');
for n_compute = [1 0]
    for f = f_V
        q = R(R(:,1) == n_compute & R(:,2) == f, :);
        fprintf('n_compute %d, share %.2f: %3d of %d loops unstable\n', n_compute, f, sum(~q(:,3)), size(q, 1));
    end
end
fprintf('\n4b. Same loops, by Ts*wp, only where the rule says stable (share <= 0.9)\n');
for n_compute = [1 0]
    edges = [0 0.1 0.3 0.5 0.8 3.2];
    for b = 1:numel(edges) - 1
        q = R(R(:,1) == n_compute & R(:,2) <= 0.9 & R(:,5) > edges(b) & R(:,5) <= edges(b+1), :);
        if isempty(q), continue, end
        e = q(q(:,3) == 1 & ~isnan(q(:,4)), 4);
        fprintf('n_compute %d, Ts*wp %.1f to %.1f: %3d of %3d unstable, phase margin error: median %.1f, 95%% %.1f, max %.1f deg\n', ...
            n_compute, edges(b), edges(b+1), sum(~q(:,3)), size(q, 1), pct(e, 0.5), pct(e, 0.95), max(e));
    end
end

%% 5. Does the discretisation method matter? (Ts = 50 ms, n_compute = 1)

fprintf('\n5. Largest stable Ts (ms) by discretisation of the controller\n');
for C_idx = 1:2
    fprintf('C%d:', C_idx);
    for method = ["tustin" "matched" "zoh" "foh" "forward" "backward"]
        fprintf('  %s %.1f', method, 1e3*largest_stable_Ts(C_V{C_idx}, G, 1, 0, 0.06, method));
    end
    fprintf('\n');
end

%% Functions

function Ts = largest_stable_Ts(C, G, n_compute, delay_other, guess, method)
% First sample time at which a closed-loop pole leaves the unit circle
    if nargin < 6, method = "tustin"; end
    r = @(Ts) radius(C, G, Ts, n_compute, delay_other, method) - 1;
    grid_V = guess*(0.1:0.05:6);
    k = find(arrayfun(r, grid_V) > 0, 1);
    if isempty(k) || k == 1, Ts = NaN; return, end
    Ts = fzero(r, grid_V([k-1 k]));
end

function rho = radius(C, G, Ts, n_compute, delay_other, method)
% Spectral radius of the sampled closed loop. c2d with 'zoh' is exact for
% the plant, including a delay that isn't a multiple of Ts.
    Gd = absorbDelay(c2d(ss(G*exp(-delay_other*tf('s'))), Ts, 'zoh'));
    Cd = ss(discretise(C, Ts, method));
    if n_compute > 0, Cd = Cd*ss(tf(1, [1 zeros(1, n_compute)], Ts)); end
    rho = max(abs(pole(feedback(Gd*Cd, 1))));
end

function Cd = discretise(C, Ts, method)
    if any(method == ["forward" "backward"])
        z = tf('z', Ts);
        if method == "forward", sz = (z - 1)/Ts; else, sz = (z - 1)/(Ts*z); end
        [n, d] = tfdata(C, 'v');
        p = numel(d) - 1; N = tf(0, 1, Ts); D = N;
        for i = 0:p, N = N + n(end-i)*sz^i; D = D + d(end-i)*sz^i; end
        Cd = minreal(N/D, 1e-6, false);
    else
        Cd = c2d(C, Ts, char(method));
    end
end

function [t, y] = sim_sampled(C, G, Ts, n_compute, delay_other, t_end)
    in = Simulink.SimulationInput('Delay_Margin_Sampled');
    in = in.setVariable('Cd', c2d(C, Ts, 'tustin'));
    in = in.setVariable('G', G);
    in = in.setVariable('Ts', Ts);
    in = in.setVariable('n_compute', n_compute);
    in = in.setVariable('delay_other', delay_other);
    % Keep the model's max step at 1 ms: Transport Delay interpolates between
    % solver steps, so large steps turn the held output into a ramp.
    in = in.setModelParameter('StopTime', num2str(t_end));
    out = sim(in);
    v = out.logsout.get('y').Values; t = v.Time; y = v.Data;
end

function [t, y] = sim_continuous(C, G, delay, t_end)
    in = Simulink.SimulationInput('Delay_Margin');
    in = in.setVariable('C', C);
    in = in.setVariable('G', G);
    in = in.setVariable('delay', delay);
    in = in.setModelParameter('StopTime', num2str(t_end), 'MaxStep', '0.001');
    out = sim(in);
    v = out.logsout.get('y').Values; t = v.Time; y = v.Data;
end
