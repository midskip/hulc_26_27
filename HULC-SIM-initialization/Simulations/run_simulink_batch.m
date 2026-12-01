function run_simulink_batch(paramsFile, outFile)

params = jsondecode(fileread(paramsFile));

mission.StartDate = datetime(2025,1,1,12,0,0);

if isfield(params, 'duration_hours')
    mission.Duration = hours(params.duration_hours);
else
    mission.Duration = hours(2.2);
end

mu_moon = 4.9028695e12;
sims_dir = fileparts(mfilename('fullpath'));

mission.Satellite.SemiMajorAxis  = params.semi_major_axis_m;
mission.Satellite.Eccentricity   = params.eccentricity;
mission.Satellite.Inclination    = params.inclination_deg;
mission.Satellite.ArgOfPeriapsis = params.arg_periapsis_deg;
mission.Satellite.RAAN           = params.raan_deg;
mission.Satellite.TrueAnomaly    = params.true_anomaly_deg;

[mass, sail] = satelliteFromParams(params);

mission.Satellite.x0 = orbitalElementsToState( ...
    mission.Satellite.SemiMajorAxis, ...
    mission.Satellite.Eccentricity, ...
    mission.Satellite.Inclination, ...
    mission.Satellite.RAAN, ...
    mission.Satellite.ArgOfPeriapsis, ...
    mission.Satellite.TrueAnomaly, ...
    mu_moon);

x0 = mission.Satellite.x0(:);

isRigid = isfield(params, 'rigid_body');

if isRigid
    rbParams = params.rigid_body;
    body = load(rbParams.body_file);
    mass = body.mass_kg;
    inertia = body.inertia_kg_m2;

    r0 = x0(1:3);
    v0 = x0(4:6);

    th0 = zeros(3, 1);
    if sail.enabled
        th0 = jsValue(fullfile(sims_dir, 'solarSailThrust.js'), ...
            [x0; sail.magnitude_N; sail.frame_code; sail.direction]);
    end

    att0 = prepareAttitude(params, [0; 1], [r0'; r0'], [v0'; v0']);
    if numel(att0.seg) > 1
        warning('run_simulink_batch:scheduleIgnored', ...
            '%s: rigid_body satellites use only the first attitude_schedule entry', params.name);
    end

    C0 = attitudeAt(att0, 0, r0, v0, th0);
    q0 = dcmToQuat(C0);

    if isfield(rbParams, 'initial_omega_deg_s')
        w0 = rbParams.initial_omega_deg_s(:) * pi / 180;
    elseif strcmp(att0.seg(1).mode, 'tidal_lock')
        hv = cross(r0, v0);
        w0 = att0.n * (C0' * (hv / norm(hv)));
    else
        w0 = zeros(3, 1);
    end

    absTol = [1e-6 * ones(1, 6), 1e-10 * ones(1, 7)];
    opts = odeset('RelTol', 1e-9, 'AbsTol', absTol);

    [tout, yout] = ode45(@(t, x) get_step_rigid(x, body, sail), ...
        [0, seconds(mission.Duration)], [x0; q0; w0], opts);

    position_icrf = yout(:, 1:3);
    velocity_icrf = yout(:, 4:6);
    q_b2icrf = yout(:, 7:10) ./ vecnorm(yout(:, 7:10), 2, 2);
    omega_body_rad_s = yout(:, 11:13);
else
    opts = odeset('RelTol', 1e-9, 'AbsTol', 1e-6);

    [tout, yout] = ode45(@(t, x) get_step(x, mass, sail), ...
        [0, seconds(mission.Duration)], x0, opts);

    position_icrf = yout(:, 1:3);
    velocity_icrf = yout(:, 4:6);
end

thrust_icrf = zeros(size(yout, 1), 3);
if sail.enabled
    for i = 1:size(yout, 1)
        thrust_icrf(i, :) = jsValue(fullfile(sims_dir, 'solarSailThrust.js'), ...
            [yout(i, 1:6)'; sail.magnitude_N; sail.frame_code; sail.direction])';
    end
end

C_b2icrf = zeros(3, 3, numel(tout));

if isRigid
    for i = 1:numel(tout)
        C_b2icrf(:, :, i) = quatToDcm(q_b2icrf(i, :)');
    end

    if isfield(rbParams, 'spin_axis')
        spinB = rbParams.spin_axis(:) / norm(rbParams.spin_axis);
    else
        [V, D] = eig((inertia + inertia') / 2);
        if norm(w0) > 0
            [~, k] = max(abs(V' * (w0 / norm(w0))));
        else
            [~, k] = max(diag(D));
        end
        spinB = V(:, k);
    end

    H0 = C_b2icrf(:, :, 1) * (inertia * omega_body_rad_s(1, :)');
    if norm(H0) > 0 && dot(H0, C_b2icrf(:, :, 1) * spinB) < 0
        spinB = -spinB;
    end

    nutation_deg = zeros(numel(tout), 1);
    for i = 1:numel(tout)
        Ci = C_b2icrf(:, :, i);
        H = Ci * (inertia * omega_body_rad_s(i, :)');
        if norm(H) > 0
            nutation_deg(i) = acosd(min(max(dot(H, Ci * spinB) / norm(H), -1), 1));
        end
    end

    rigid_info = struct('cm_stl_m', body.cm_stl_m(:)', 'extent_m', body.extent_m, ...
        'n_voxels', body.n_voxels, 'voxel_m', body.voxel_m, 'mass_kg', body.mass_kg, ...
        'spin_axis_body', spinB', 'inertia_kg_m2', inertia);
else
    att = prepareAttitude(params, tout, position_icrf, velocity_icrf);
    for i = 1:numel(tout)
        C_b2icrf(:, :, i) = attitudeAt(att, tout(i), position_icrf(i, :)', velocity_icrf(i, :)', thrust_icrf(i, :)');
    end
end

orbit_params = params;

[outDir, ~, ~] = fileparts(outFile);
if ~isempty(outDir) && ~exist(outDir, 'dir')
    mkdir(outDir);
end

saveVars = {'tout', 'yout', 'position_icrf', 'velocity_icrf', 'thrust_icrf', 'C_b2icrf', 'mass', 'sail', 'orbit_params'};
if isRigid
    saveVars = [saveVars, {'q_b2icrf', 'omega_body_rad_s', 'nutation_deg', 'rigid_info'}];
end

save(outFile, saveVars{:}, '-v7.3');

fprintf('Saved results for "%s" to %s\n', params.name, outFile);

end
