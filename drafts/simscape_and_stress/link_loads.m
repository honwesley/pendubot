%LINK_LOADS  UNFINISHED DRAFT, run only in Octave so far, not in MATLAB. Largest loads on the links during swing-up, and a hand stress check of link 1.
% Prints a table, saves link_loads.png and link_loads.csv in this folder.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Method: run the LQR swing-up from hanging, then get the elbow and shoulder forces
% from Newton's second law. Done with the solid-bar masses and the CAD estimates.
% Nothing here was measured. The loads come from the simulated motion.

outdir = fileparts(mfilename('fullpath'));
addpath(outdir, fullfile(outdir, '..', '..', 'matlab'));
w = 2*0.0254;  t = 0.25*0.0254;     % link width and thickness [m]
e = t + 0.008;                      % ASSUMPTION from CAD: distance between link mid-planes [m]
Sy = 240e6;                         % 6061-T6 minimum yield strength, handbook value [Pa]
sets  = {params(), params_cad()};
names = {'solid bar', 'CAD estimate'};
rows  = zeros(2, 9);
fig = figure('Color', 'w');
for i = 1:2
    p = sets{i};
    r = run_case('lqr', p.x0_hang, 8, 0, p, p, controller_params(p), true);
    L = joint_forces(r, p);

    N  = max(abs(L.axial));                  % largest pull or push along link 1, at the shoulder [N]
    Mi = max(abs(L.Mmax));                   % largest bending moment in the plane of motion [N*m]
    Mo = max(abs(L.elbowAxial))*e;           % out of plane: elbow pull times link offset [N*m]
    T  = max(abs(L.elbowShear))*e;           % twist: sideways elbow force times link offset [N*m]
    sN = N/(w*t);  sI = Mi/(t*w^2/6);  sO = Mo/(w*t^2/6);
    k  = 0.63*t/w;
    sT = 3*T/(w*t^2*(1 - k));                % thin rectangle in torsion, shear stress [Pa]
    s  = sqrt((sN + sI + sO)^2 + 3*sT^2);    % all peaks added as if at the same time and place

    fprintf('\nMasses: %s\n', p.massSource);
    fprintf('  Largest elbow force %.1f N, largest shoulder force %.1f N\n', max(L.elbow), max(L.shoulder));
    fprintf('  Pull or push            %7.2f N     %6.2f MPa\n', N,  sN/1e6);
    fprintf('  Bending, in plane       %7.3f N*m   %6.2f MPa\n', Mi, sI/1e6);
    fprintf('  Bending, out of plane   %7.3f N*m   %6.2f MPa\n', Mo, sO/1e6);
    fprintf('  Twist                   %7.3f N*m   %6.2f MPa (shear)\n', T, sT/1e6);
    fprintf('  Combined, no holes      %.2f MPa, yield / stress = %.0f\n', s/1e6, Sy/s);
    ang = atan2(sin(r.x(1:2,end)), cos(r.x(1:2,end)));
    fprintf('  Swing-up ended %.3g deg from upright\n', max(abs(ang))*180/pi);
    rows(i,:) = [N Mi Mo T sN/1e6 sI/1e6 sO/1e6 sT/1e6 s/1e6];

    subplot(2,1,i);
    plot(r.t(1:end-1), L.elbow, r.t(1:end-1), L.shoulder, 'LineWidth', 1); grid on;
    ylabel('Force [N]'); legend('Elbow', 'Shoulder'); title(['Joint forces, ' names{i} ' masses']);
end
xlabel('Time [s]');
print(fig, fullfile(outdir, 'link_loads.png'), '-dpng', '-r150');
fid = fopen(fullfile(outdir, 'link_loads.csv'), 'w');
fprintf(fid, 'masses,axial_N,in_plane_Nm,out_of_plane_Nm,twist_Nm,axial_MPa,in_plane_MPa,out_of_plane_MPa,twist_shear_MPa,combined_no_holes_MPa\n');
for i = 1:2, fprintf(fid, '%s%s\n', names{i}, sprintf(',%.4g', rows(i,:))); end
fclose(fid);
fprintf('\nSaved link_loads.png and link_loads.csv\n');
