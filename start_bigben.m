function start_bigben(action)
%START_BIGBEN The one entry point of the BigBen project (MATLAB R2025b).
%   start_bigben               prepare paths, parameters and gains, then print the menu
%   start_bigben simulate      ... and open the hybrid simulation model
%   start_bigben dashboard     ... and open the real-time dashboard with the 3-D digital twin
%   start_bigben verify        ... and run the self-check (verify_bigben)
%   start_bigben results       ... and regenerate the simulation metrics table and plots
%
% Everything is computed from furuta_parameters.m (plant), Control/design_controllers.m (PID, pole
% placement, LQR) and Control/design_swingup.m (swing-up and supervisor values), so the model, the
% ESP32 and the dashboard always use the same numbers.
arguments
    action (1,1) string {mustBeMember(action, ["", "simulate", "dashboard", "verify", "results"])} = ""
end
assert(strcmp(version('-release'), '2025b'), 'BigBen targets MATLAB R2025b (running R%s).', version('-release'));

root = fileparts(mfilename('fullpath'));
addpath(root, fullfile(root, 'Modeling'), fullfile(root, 'Modeling', 'Subsystems'), ...
    fullfile(root, 'Modeling', 'Analytical (lagrangian)'), fullfile(root, 'Control'), ...
    fullfile(root, 'Hardware'), fullfile(root, 'Hardware', 'MATLAB'), ...
    fullfile(root, 'URDF'), fullfile(root, 'URDF', 'BigBen', 'meshes'));

%% Plant, swing-up / supervisor values and the three controllers -> base workspace (read by the models)
fit = furuta_parameters();
S = design_swingup();
D = design_controllers(print=false);
put('bigBenRoot', root);
put('fit', fit);
put('motor', struct('Rm', fit.Rm, 'Kt', fit.Kt, 'Ke', fit.Ke));
for f = string(fieldnames(S)).'
    put(f, S.(f));
end
put('swingup', S.swingup);
put('A', D.A);  put('B', D.B);
put('chipParams', D.chip);  put('chipK', D.K);          % read by the dashboard
put('K_lqr_sim', D.K_lqr_sim);  put('K_pp_sim', D.K_pp_sim);  put('pidGains', D.pidGains);
put('bigBenUpright', 0);          % theta1 = 0 is upright (verified by verify_bigben)
put('bigBenReleaseDeg', 180);     % pendulum start angle, degrees (0 upright, 180 = hanging at rest, as on the rig)
fprintf('\nBigBen ready (R2025b). Gains: LQR %s | PP %s | PID K5 %.3f\n', ...
    mat2str(D.K_lqr_sim, 4), mat2str(D.K_pp_sim, 4), -D.pidGains.KiArm);

switch action
    case "simulate",  open_system('BigBen_Hybrid');
    case "dashboard", BigBenDashboard();
    case "verify",    evalin('base', 'verify_bigben');
    case "results",   run_simulations();
    otherwise
        fprintf(['\nWhat next?\n  start_bigben simulate    open BigBen_Hybrid (selector 1 PID, 2 PP, 3 LQR, 4 zero V, 5 swing-up, 6 hybrid)\n' ...
            '  start_bigben dashboard   real-time dashboard + 3-D digital twin (hardware or replay)\n' ...
            '  start_bigben verify      self-check\n  start_bigben results     simulation metrics table and plots\n']);
end
end

function put(name, value)
assignin('base', char(name), value);
end
