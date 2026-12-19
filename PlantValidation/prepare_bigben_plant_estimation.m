function si = prepare_bigben_plant_estimation()
%PREPARE_BIGBEN_PLANT_ESTIMATION Set up fitted parameters, do not optimize.
% Estimate only on the five original estimation trials. Keep +/-4 V held
% out for independent validation in the comparison session.
model = 'BigBen_Simscape_Pulse_Coast_ID';
si = prepare_bigben_plant_estimator(model);
si.Experiments = si.Experiments(1:5);
names = {'fit.J0','fit.Ke','fit.b0','fit.Fc0'};
parameters = sdo.getParameterFromModel(model,names);
minimum = [1e-6 1e-6 0 0];
scale = [0.005 0.4 0.008 0.15];
for k = 1:numel(parameters)
    parameters(k).Minimum = minimum(k);
    parameters(k).Maximum = Inf;
    parameters(k).Scale = scale(k);
    parameters(k).Free = true;
end
si.Parameters = parameters;
end
