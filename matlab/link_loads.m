%LINK_LOADS  Section 11.2: largest loads on link 1, and a hand stress check.
% Run from the matlab folder. Prints a table and saves link_loads.png, link_loads.csv
% and link_loads_runs.csv in ../results. cad/link_fea.py reads link_loads.csv.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Method: simulate, then get the joint forces from Newton's second law (joint_forces.m).
% Runs: swing-up from hanging with each controller, and a fall from 5 deg with the motor off.
% The CAD masses use only LQR and the fall, because PID was not tuned for them.
% The largest value of each load over all runs is used, as if they all happened at once.
% Nothing here was measured. The loads come from the simulated motion.

outdir = fullfile(fileparts(mfilename('fullpath')), '..', 'results');
w = 2*0.0254;  t = 0.25*0.0254;     % link width and thickness [m]
e = t + 0.008;                      % ASSUMPTION from CAD: distance between link mid-planes [m]
Sy = 240e6;                         % 6061-T6 minimum yield strength, published value [Pa]
sets  = {params(), params_cad()};
names = {'solid bar', 'CAD estimate'};
kinds = {{'lqr', 'pid', 'fuzzy', 'nmpc', 'fall'}, {'lqr', 'fall'}};
rows  = zeros(2, 9);
fig = figure('Color', 'w');
fr = fopen(fullfile(outdir, 'link_loads_runs.csv'), 'w');
fprintf(fr, 'masses,run,elbow_N,shoulder_N,axial_N,in_plane_Nm,out_of_plane_Nm,twist_Nm,torque_balance_error_Nm\n');
for i = 1:2
    p = sets{i};  c = controller_params(p);
    fprintf('\nMasses: %s\n', p.massSource);
    fprintf('  %-6s %9s %11s %9s %13s %15s %9s\n', 'Run', 'Elbow [N]', 'Shoulder [N]', 'Pull [N]', 'In plane [Nm]', 'Out of pl. [Nm]', 'Twist [Nm]');
    peak = zeros(1, 4);
    subplot(2,1,i); hold on; grid on;
    for j = 1:numel(kinds{i})
        k = kinds{i}{j};
        if strcmp(k, 'fall')
            pOff = p;  pOff.tauMax = 0;          % the controller may ask for nothing: motor off
            r = run_case('lqr', p.x0_balance, 8, 0, pOff, p, c, true);
        else
            r = run_case(k, p.x0_hang, 8, 0, p, p, c, true);
            m = run_metrics(r, 0);
            if isnan(m.settle), warning('%s swing-up did not settle', k); end
        end
        L = joint_forces(r, p);
        v = [max(abs(L.axial)), ...              % pull or push along link 1, at the shoulder [N]
             max(abs(L.Mmax)), ...               % bending in the plane of motion [N*m]
             max(abs(L.elbowAxial))*e, ...       % bending out of plane: elbow pull times link offset [N*m]
             max(abs(L.elbowShear))*e];          % twist: sideways elbow force times link offset [N*m]
        fprintf('  %-6s %9.1f %11.1f %9.1f %13.3f %15.3f %9.3f\n', k, max(L.elbow), max(L.shoulder), v);
        fprintf(fr, '%s,%s%s\n', names{i}, k, sprintf(',%.4g', max(L.elbow), max(L.shoulder), v, max(abs(L.check))));
        peak = max(peak, v);
        plot(r.t(1:end-1), L.elbow, 'LineWidth', 1);
    end
    ylabel('Elbow force [N]'); legend(kinds{i}); title(['Elbow force, ' names{i} ' masses']);

    N = peak(1);  Mi = peak(2);  Mo = peak(3);  T = peak(4);
    sN = N/(w*t);  sI = Mi/(t*w^2/6);  sO = Mo/(w*t^2/6);
    sT = 3*T/(w*t^2*(1 - 0.63*t/w));             % thin rectangle in torsion, shear stress [Pa]
    s  = sqrt((sN + sI + sO)^2 + 3*sT^2);
    fprintf('  Largest of each, and the stress in the plain bar:\n');
    fprintf('  Pull or push            %7.2f N     %6.2f MPa\n', N,  sN/1e6);
    fprintf('  Bending, in plane       %7.3f N*m   %6.2f MPa\n', Mi, sI/1e6);
    fprintf('  Bending, out of plane   %7.3f N*m   %6.2f MPa\n', Mo, sO/1e6);
    fprintf('  Twist                   %7.3f N*m   %6.2f MPa (shear)\n', T, sT/1e6);
    fprintf('  Combined, no holes      %.2f MPa, yield / stress = %.0f\n', s/1e6, Sy/s);
    rows(i,:) = [peak sN/1e6 sI/1e6 sO/1e6 sT/1e6 s/1e6];
end
fclose(fr);
xlabel('Time [s]');
print(fig, fullfile(outdir, 'link_loads.png'), '-dpng', '-r150');
fid = fopen(fullfile(outdir, 'link_loads.csv'), 'w');
fprintf(fid, 'masses,axial_N,in_plane_Nm,out_of_plane_Nm,twist_Nm,axial_MPa,in_plane_MPa,out_of_plane_MPa,twist_shear_MPa,combined_no_holes_MPa\n');
for i = 1:2, fprintf(fid, '%s%s\n', names{i}, sprintf(',%.4g', rows(i,:))); end
fclose(fid);
fprintf('\nSaved link_loads.png, link_loads.csv and link_loads_runs.csv in results\n');
