function sfun_pendubot_controller(block)
%SFUN_PENDUBOT_CONTROLLER  Swing-up and balance block. Input x, output [tau; mode].
% c.kind in the workspace picks the balance controller.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
setup(block);
end

function setup(block)
block.NumDialogPrms     = 2;
block.DialogPrmsTunable = {'Nontunable', 'Nontunable'};
block.NumInputPorts     = 1;
block.NumOutputPorts    = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions        = 4;
block.InputPort(1).DatatypeID        = 0;
block.InputPort(1).Complexity        = 'Real';
block.InputPort(1).SamplingMode      = 'Sample';
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions       = 2;
block.OutputPort(1).DatatypeID       = 0;
block.OutputPort(1).Complexity       = 'Real';
block.OutputPort(1).SamplingMode     = 'Sample';
block.SampleTimes = [block.DialogPrm(1).Data.Ts 0];    % runs at 1 kHz
block.RegBlockMethod('PostPropagationSetup', @memory);
block.RegBlockMethod('InitializeConditions', @start);
block.RegBlockMethod('Outputs', @outputs);
block.RegBlockMethod('Update', @update);
end

function memory(block)
block.NumDworks = 2;
names = {'state', 'next'};                             % [mode; controller memory], now and next step
for i = 1:2
    block.Dwork(i).Name            = names{i};
    block.Dwork(i).Dimensions      = 1 + block.DialogPrm(2).Data.nMem;
    block.Dwork(i).DatatypeID      = 0;
    block.Dwork(i).Complexity      = 'Real';
    block.Dwork(i).UsedAsDiscState = (i == 1);
end
end

function start(block)
n = 1 + block.DialogPrm(2).Data.nMem;
block.Dwork(1).Data = zeros(n, 1);                     % start in swing-up
block.Dwork(2).Data = zeros(n, 1);
end

function outputs(block)
s = block.Dwork(1).Data;
[tau, mode, mem] = hybrid_controller(block.InputPort(1).Data, s(1), ...
    block.DialogPrm(1).Data, block.DialogPrm(2).Data, s(2:end));
block.Dwork(2).Data = [mode; mem];
block.OutputPort(1).Data = [tau; mode];
end

function update(block)
block.Dwork(1).Data = block.Dwork(2).Data;
end
