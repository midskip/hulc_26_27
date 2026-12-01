function x_dot = get_step_rigid(state, body, sail)
arguments (Input)
    state (13,1) double
    body (1,1) struct
    sail (1,1) struct
end

arguments (Output)
    x_dot (13,1) double
end

mu_moon = 4.9028695e12;
sims_dir = fileparts(mfilename('fullpath'));

r = state(1:3);
v = state(4:6);
q = state(7:10) / norm(state(7:10));
w = state(11:13);

C = quatToDcm(q);
bI = (C * body.voxel_pos_m')';

[da, tauI] = voxelGravity(r, bI, body.voxel_mass_kg, mu_moon);

F_earth = jsValue(fullfile(sims_dir, 'earthGravityForce.js'), state(1:6));

if sail.enabled
    F_thrust = jsValue(fullfile(sims_dir, 'solarSailThrust.js'), ...
        [state(1:6); sail.magnitude_N; sail.frame_code; sail.direction(:)]);
else
    F_thrust = zeros(3, 1);
end

a = -mu_moon * r / norm(r)^3 + da + (F_earth + F_thrust) / body.mass_kg;

I = body.inertia_kg_m2;
tauB = C' * tauI;
w_dot = I \ (tauB - cross(w, I * w));

q_dot = 0.5 * [-q(2) * w(1) - q(3) * w(2) - q(4) * w(3); ...
                q(1) * w(1) + q(3) * w(3) - q(4) * w(2); ...
                q(1) * w(2) - q(2) * w(3) + q(4) * w(1); ...
                q(1) * w(3) + q(2) * w(2) - q(3) * w(1)];

x_dot = [v; a; q_dot; w_dot];
end

function [da, tauI] = voxelGravity(r, bI, mv, mu)
R2 = r' * r;
R = sqrt(R2);

qd = 2 * (bI * r) + sum(bI .^ 2, 2);
c = sqrt(R2 + qd);
c3 = c .^ 3;

f = -qd .* (R2 + R * c + c .^ 2) ./ ((R + c) * R^3 .* c3);
dg = -mu * (bI ./ c3 + f * r');

da = mean(dg, 1)';
tauI = mv * sum(cross(bI, dg, 2), 1)';
end
