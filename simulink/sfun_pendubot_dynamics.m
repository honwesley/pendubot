function sfun_pendubot_dynamics(block)
%SFUN_PENDUBOT_DYNAMICS  State derivative block. Input [x; tau; d1; d2], output xdot.
%
% SIGN AND STATE CONVENTION (confirmed; from pendubot-modeling.pdf, sec. 1.1)
%   q1 absolute from vertically UP, q2 RELATIVE to link 1, positive toward +x.
%   x = [q1; q2; q1dot; q2dot].  Upright: zeros.  Hanging: q1 = pi.
%
% Level-2 MATLAB S-function: runs the validated .m file directly, no C compiler.
setup(block);
end

function setup(block)
block.NumDialogPrms     = 1;                 % p, from params()
block.DialogPrmsTunable = {'Nontunable'};
block.NumInputPorts     = 1;
block.NumOutputPorts    = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;
block.InputPort(1).Dimensions        = 7;
block.InputPort(1).DatatypeID        = 0;    % double
block.InputPort(1).Complexity        = 'Real';
block.InputPort(1).SamplingMode      = 'Sample';
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions       = 4;
block.OutputPort(1).DatatypeID       = 0;
block.OutputPort(1).Complexity       = 'Real';
block.OutputPort(1).SamplingMode     = 'Sample';
block.SampleTimes = [0 0];                   % continuous
block.RegBlockMethod('Outputs', @outputs);
end

function outputs(block)
u = block.InputPort(1).Data;
p = block.DialogPrm(1).Data;
block.OutputPort(1).Data = pendubot_dynamics(u(1:4), u(5), p, u(6:7));
end
