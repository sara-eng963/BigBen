function organise_model()
%ORGANISE_MODEL Give BigBen_Hybrid readable block names and labelled areas (rubric: "model organisation").
%   organise_model        renames generic blocks, adds a header note and area labels, saves in R2025b.
% Safe to run more than once. It does NOT rename the blocks that scripts address by name
% ('Controller', 'Hybrid_Controller', 'Motor command', 'Swing_up').
mdl = 'BigBen_Hybrid';
root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(root, 'Modeling'), fullfile(root, 'Modeling', 'Subsystems'));
load_system(mdl);

renames = {'Subsystem',        'Plant (Simscape Multibody)'; ...   % referenced model BigBen_Plant
           'Subsystem1',       'LQR Controller'; ...               % referenced model Lqr
           'Pid Controller',   'PID Controller'; ...
           'MATLAB Function',  'Wrap pendulum angle'; ...          % alpha = atan2(sin(q1-upright), cos(q1-upright))
           'Constant1',        'Upright angle'; ...
           'Constant2',        'Stabilizer used by the hybrid'};
for k = 1:size(renames, 1)
    old = [mdl '/' renames{k,1}];
    if ~isempty(find_system(mdl, 'SearchDepth', 1, 'Name', renames{k,1}))
        set_param(old, 'Name', renames{k,2});
    end
end

% remove earlier labels made by this script, then add them again
old = find_system(mdl, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'annotation');
for a = old(:).'
    try, if startsWith(get_param(a, 'Tag'), 'BB:') || startsWith(get_param(a, 'Name'), 'BB:'), delete(a); end, catch, end
end
note(mdl, 'BB:header', [-125 -120], ...
    ['BigBen: Furuta pendulum, hybrid control (R2025b).  Convention: SI units, x = [theta0; dtheta0; theta1; dtheta1], ' ...
     'theta1 = 0 upright.' newline ...
     'Run start_bigben first (parameters and gains). Controller = 1 PID, 2 Pole placement, 3 LQR, 4 zero V, 5 swing-up only, ' ...
     '6 hybrid (Stateflow). Gains come from Control/design_controllers.m, swing-up values from Control/design_swingup.m.'], 13, true);
note(mdl, 'BB:controllers', [-125 -50], 'STABILISERS: PID (arm integral), pole placement, LQR. Same state feedback form Vm = -K x.', 11, false);
note(mdl, 'BB:plant', [345 -55], 'PLANT: Simscape Multibody from the URDF/CAD (direct drive), joints with Coulomb + viscous friction. Motor command (supply limit 10 V, as on the ESP32) is the block under the selector.', 11, false);
note(mdl, 'BB:swing', [-110 345], 'SWING-UP: energy law (Astrom and Furuta) used by the hybrid supervisor.', 11, false);
note(mdl, 'BB:hybrid', [560 175], 'SUPERVISOR (Stateflow): SWING-UP, STABILIZATION, RECOVERY, ARM RETURN, SAFE STOP. Same guards as the chip.', 11, false);

if ~isempty(find_system(mdl, 'SearchDepth', 1, 'Name', 'Stabilizer used by the hybrid')), set_param([mdl '/Stabilizer used by the hybrid'], 'ShowName', 'off'); end   % its value (SU_stabController) is printed in the block
set_param(mdl, 'Description', 'BigBen hybrid simulation: Simscape plant, PID / pole placement / LQR stabilisers, Stateflow supervisor.');
save_system(mdl);
fprintf('BigBen_Hybrid organised and saved (R%s).\n', version('-release'));
end

function note(mdl, name, pos, text, fs, bold)
a = Simulink.Annotation(mdl, text);
a.Tag = name;  a.Position = pos;  a.FontSize = fs;
if bold, a.FontWeight = 'bold'; end
a.ForegroundColor = 'blue';
end
