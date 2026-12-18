
function [p, pNum, parameterMode] = furuta_parameters(symbolicParams)
%FURUTA_PARAMETERS Shared physical parameters for the Furuta pendulum.
%
% Inputs:
%   symbolicParams - Parameter vector from symbolic_lagrangian.m
%
% Outputs:
%   p             - Named parameter structure
%   pNum          - Numerical vector in the symbolic model's order
%   parameterMode - Selected parameter source
%
% All models must use this function.
% Do not duplicate parameter values in other scripts.

%% 1. Parameter Mode
if nargin == 0
    symbolicParams = [];
end
parameterMode = "identified";

% Team identification, SI units. J0 is about the drive axis without
% the pendulum. The J1 terms are through the pendulum COM.
p.J0 = 0.0048619;
p.b0 = 0.0054555;
p.Fc0 = 0.14609;
p.Rm = 3.711;
p.Kt = 0.45837;
p.Ke = 0.45482;
p.m1 = 0.0248;
p.L0 = 0.0768;
p.l1 = 0.031;
p.g = 9.81;
p.J1r = 4.05622e-5;
p.J1t = 4.05622e-5;
p.J1a = 0;
p.b1 = 1.3008e-5;
p.Fc1 = 1.7515e-4;
p.eps0 = 0.05;
p.eps1 = 0.05;

%% 3. Build Parameter Vector
% Read parameter names directly from symbolic_lagrangian.m.
% This avoids duplicating the parameter ordering.

pNum = zeros(numel(symbolicParams), 1);

for k = 1:numel(symbolicParams)
    name = char(symbolicParams(k));

    if ~isfield(p, name)
        error('Missing parameter in furuta_parameters: %s', name);
    end

    pNum(k) = p.(name);
end

%% 4. Validate Parameters
if any(~isfinite(pNum)) || ~isreal(pNum)
    error('Missing or invalid parameters in mode: %s', ...
          parameterMode);
end

positiveParams = [p.J0, p.J1r, p.J1t, p.m1, ...
                  p.L0, p.l1, p.g, p.Rm, p.Kt, p.Ke, p.eps0, p.eps1];

nonnegativeParams = [p.J1a, p.b0, p.b1, p.Fc0, p.Fc1];

if any(positiveParams <= 0) || any(nonnegativeParams < 0)
    error('Nonphysical Furuta parameter values.');
end

end
