%MAKE_REFERENCE  Draft: torques from the MATLAB controller for random states, for compare.py.
% Run from this folder, in Octave with the control package or in MATLAB. Writes inN.bin and refN.bin.
if exist('OCTAVE_VERSION', 'builtin'), pkg load control; end
addpath(fullfile('..', '..', 'matlab'));
p = params();  c = controller_params(p);  kinds = {'lqr', 'pid', 'fuzzy', 'nmpc'};
count = [1000 1000 1000 240];                    % NMPC is slow, so fewer
rand('seed', 7); %#ok<RAND>
for kk = 1:4
    c.kind = kinds{kk};  in = zeros(7, count(kk));  ref = zeros(2, count(kk));
    for j = 1:count(kk)
        mode = mod(floor(j/2), 2);
        if mod(j, 2), x = [2*pi*rand(2,1) - pi; 20*rand(2,1) - 10];     % anywhere
        else,         x = (2*rand(4,1) - 1).*[0.15; 0.15; 1; 1]; end    % near upright
        x = double(single(x));                   % exactly what the C code receives
        [t, m] = hybrid_controller(x, mode, p, c, zeros(c.nMem, 1));
        in(:,j) = [kk-1; 1; mode; x];  ref(:,j) = [t; m];
    end
    f = fopen(sprintf('in%d.bin', kk), 'w');   fwrite(f, in, 'double');   fclose(f);
    f = fopen(sprintf('ref%d.bin', kk), 'w');  fwrite(f, ref, 'double');  fclose(f);
end
