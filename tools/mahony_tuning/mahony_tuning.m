% SPDX-License-Identifier: MIT
%
% Copyright (c) 2026 Jakub Marszałek
%
% This software is provided "as is", without warranty of any kind.
% See the LICENSE file for details.

% NOTE:
%  I recommend to disable filtering on the MCU by setting both P and I
%  gains to 0. This will let you to compare how the filter gains affect 
%  the attitude.

clc; clear; close all;

% Source csv file
CSV_FILE = "example_session.csv"; % <-- Enter the source file name

% Mahony filter parameters
q        = single([1, 0, 0, 0]);
integral = single([0, 0, 0, 0]);

% ------ Adjust Kp and Ki to tune the filter ------

Kp = single(  1.00  );  % Proportional part gain - P
Ki = single(  0.01  );  % Integral part gain     - I

%--------------------------------------------------

% Miscellaneous parameters - match with the MCU
norm_tol       = single(1e-6);
integral_limit = single(0.02);

% Error counters
dt_errors      = 0;
q_norm_errors  = 0;

% Read data from csv file
data = readtable(CSV_FILE);

dt_v = single(data.dt);
gx_v = single(deg2rad(data.gx));
gy_v = single(deg2rad(data.gy));
gz_v = single(deg2rad(data.gz));
ax_v = single(-data.ax);
ay_v = single(-data.ay);
az_v = single(-data.az);

roll_mcu  = single(data.roll);
pitch_mcu = single(data.pitch);

len = length(dt_v);

% Sim angles vector
roll_mat  = zeros(len, 1, "single");
pitch_mat = zeros(len, 1, "single");

% Time vector for plots
curr_time = 0.0;
time_vec = zeros(len, 1);

% Mahony filter algorithm
for i = 1:len
    curr_dt = dt_v(i);

    if (curr_dt < 0)
        dt_errors = dt_errors + 1;
    end

    time_vec(i) = curr_time;
    curr_time = curr_time + curr_dt;

    gx = gx_v(i);
    gy = gy_v(i);
    gz = gz_v(i);
    ax = ax_v(i);
    ay = ay_v(i);
    az = az_v(i);

    % Current quaternion
    w = q(1);
    x = q(2);
    y = q(3);
    z = q(4);

    % Gravity estimation
    vx = 2 * (x * z - y * w);
    vy = 2 * (y * z + x * w);
    vz = 1 - 2 * (x * x + y * y);

    % Initialize the error variables
    ea_x = 0.0; ea_y = 0.0; ea_z = 0.0;

    % Acc vector normalization
    a_norm = sqrt(ax * ax + ay * ay + az * az);
    if (a_norm > norm_tol)
        ax_norm = ax / a_norm;
        ay_norm = ay / a_norm;
        az_norm = az / a_norm;

        % Calculate error - a x v
        ea_x = ay_norm * vz - az_norm * vy;
        ea_y = az_norm * vx - ax_norm * vz;
        ea_z = ax_norm * vy - ay_norm * vx;
    end

    % Proportional part - P
    wp_x = Kp * ea_x;
    wp_y = Kp * ea_y;
    wp_z = Kp * ea_z;

    % Integral part - I
    if (Ki > 0.0)
        wi_x = integral(1) + Ki * ea_x * curr_dt;
        wi_y = integral(2) + Ki * ea_y * curr_dt;
        wi_z = integral(3) + Ki * ea_z * curr_dt;

        integral(1) = clamp_integral(wi_x, integral_limit);
        integral(2) = clamp_integral(wi_y, integral_limit);
        integral(3) = clamp_integral(wi_z, integral_limit);
    end

    % Correct the angular velocity
    gx_c = gx + wp_x + integral(1);
    gy_c = gy + wp_y + integral(2);
    gz_c = gz + wp_z + integral(3);

    % Derivative of the quaternion
    dw = 0.5 * (-x * gx_c - y * gy_c - z * gz_c);
    dx = 0.5 * ( w * gx_c + y * gz_c - z * gy_c);
    dy = 0.5 * ( w * gy_c - x * gz_c + z * gx_c);
    dz = 0.5 * ( w * gz_c + x * gy_c - y * gx_c);
   
    % Quaternion integration and normalization
    new_w = w + curr_dt * dw;
    new_x = x + curr_dt * dx;
    new_y = y + curr_dt * dy;
    new_z = z + curr_dt * dz;
    
    q_norm = sqrt(new_w * new_w + new_x * new_x + new_y * new_y + new_z * new_z);
    if (q_norm > norm_tol)
        q(1) = new_w / q_norm;
        q(2) = new_x / q_norm;
        q(3) = new_y / q_norm;
        q(4) = new_z / q_norm;
    else
        q_norm_errors = q_norm_errors + 1;
    end

    % Get the Euler angles
    [roll_mat(i), pitch_mat(i)] = get_roll_pitch(q(1), q(2), q(3), q(4));
end

% Draw plots
figure();
plot(time_vec, roll_mcu, "b--", "LineWidth", 1.0);
hold on;
plot(time_vec, roll_mat, "r", "LineWidth", 1.0);
grid on;
title("Mahony filter simulation: roll (X) - Kp = " + Kp + ", Ki = " + Ki);
xlabel("time [s]");
ylabel("value [°]")
legend("MCU log", "SIM");

figure();
plot(time_vec, pitch_mcu, "b--", "LineWidth", 1.0);
hold on;
plot(time_vec, pitch_mat, "r", "LineWidth", 1.0);
grid on;
title("Mahony filter simulation: pitch (Y) - Kp = " + Kp + ", Ki = " + Ki);
xlabel("time [s]");
ylabel("value [°]");
legend("MCU log", "SIM");

% Display error counters
disp("dt errors:");
disp(dt_errors);

disp("q norm errors:")
disp(q_norm_errors)

% Helpers
function integral_bias = clamp_integral(value, limit)
    if (value > limit) 
        integral_bias = limit;
    elseif (value < -limit)
        integral_bias = -limit;
    else
        integral_bias = value;
    end
end

function [roll, pitch] = get_roll_pitch(w, x, y, z)
    roll_rad = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));

    s = 2 * (w * y - z * x);
    s_clamp = max(-1, min(1, s));
    pitch_rad = asin(s_clamp);

    roll  = rad2deg(roll_rad);
    pitch = rad2deg(pitch_rad); 
end