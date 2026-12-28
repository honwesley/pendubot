function net = load_network(name)
%LOAD_NETWORK  Reads rl/networks/<name>.csv, such as 'swingup_seed1', for rl_torque.
%   The file is one column: W1 row by row, b1, W2, b2, W3, b3. Written by export_networks.py.
v = readmatrix(fullfile(fileparts(mfilename('fullpath')), 'networks', [name '.csv']));
n = [6 64 64 1];  k = 0;
for i = 1:3
    net.(sprintf('W%d', i)) = reshape(v(k + (1:n(i)*n(i+1))), n(i), n(i+1)).';  k = k + n(i)*n(i+1);
    net.(sprintf('b%d', i)) = v(k + (1:n(i+1)));  k = k + n(i+1);
end
assert(k == numel(v), 'Unexpected network size');
end
