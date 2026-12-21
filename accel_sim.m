clear; clc; close all;

%% VEHICLE PARAMS 
T0 = 230; % Motor starting (stall) torque [N *m]
P_nom = 80e3; % Motor nominal (max) mechanical power output [W]
eta_motor = 0.95; % Motor efficiency, constant at all RPMs [ -]
gearRatio = 3.5; % Motor RPM / wheel RPM [-]
eta_drive = 0.97; % Drivetrain (chain/gear) efficiency [-]
maxRPM = 6500; % Motor rev limit [rpm]

mu_s = 1.5; % Tire static (peak) friction coefficient [-]
mu_k = 1.2; % Tire sliding friction coefficient [-]
D_tire = 0.406; % Tire diameter (16 in) [m]

m = 280; % Total mass incl. driver [kg]
frontPct0 = 45; % Static % of weight on the front wheels [%]
h_cg = 0.30;  % CG height [m]
L = 1.55; % Wheelbase


%% SIM PARAMS
dt = 1e-3; % Timestep [s]
trackLength = 75; % Distance to stop at (FSAE accel = 75 m) [m]
targetSpeed = Inf; % Speed to stop at (Inf = run full track) [m/s]
tMax = 20; % safety cap on simulated time [s]
tractionControl = true; % false = full motor torque (shows burnout)

%% DERIVED CONSTANTS
g = 9.81; % [m/s^2]
r = D_tire/2; % tire radius [m]
W = m*g; % total weight [N]
Wf0 = W*frontPct0/100; % static front load [N]
Wr0 = W-Wf0; % static rear load [N]
omegaC = P_nom/T0; % critical motor speed where T0*omega = P_nom [rad/s]
omegaMax = maxRPM*2*pi/60; % motor rev limit [rad/s]

if mu_s * h_cg / L >= 1
    error("Static friction limit is exceeded. Reduce mu_s*h_cg/L or increase L.");
end

a_wheelie = g*(frontPct0/100)*L/h_cg;

fprintf('Critical motor speed: %.0f rpm\n', omegaC*60/(2*pi));
fprintf('Front wheels lift at: %.2f g\n', a_wheelie/g);

%% PREALLOCATE
N = ceil(tMax/dt) + 1;
t = zeros(N,1); % time [s]
x = zeros(N,1); % position [m]
v = zeros(N,1); % velocity [m/s]
a = zeros(N,1); % acceleration [m/s^2]
frontPct = zeros(N,1); % % of weight on front [%]
P_mech = zeros(N,1); % motor mechanical output [W]
P_elec = zeros(N,1); % motor electrical input [W]
F_trac = zeros(N,1); % rear tire traction limit [N]
F_motor = zeros(N,1); % force motor could supply [N]
slipping = false(N,1); % true if rear tires are spinning

%% EULER INTEGRATION
k = 1;
while true
    % ---- 1. Motor. available torque at current speed ----
    % wheels assumed rolling without slip -> motor speed follows car speed
    omegaWheel = v(k) / r; % [rad/s]
    omegaMotor = omegaWheel*gearRatio; % [rad/s]
    if omegaMotor >= omegaMax
        T_avail = 0; % on the rev limiter
    elseif omegaMotor <= omegaC
        T_avail = T0; % constant-torque region
    else
        T_avail = P_nom/omegaMotor; % constant-power region (T - 1/RPM)
    end

    % Force at the rear contact patches the motor could produce
    F_motor(k) = T_avail*gearRatio*eta_drive/r;

    % ---- 2. Tire: max force before slipping including load transfer ----
    % Rear load depends on accel: Nr = Wr0 + (h/L)*m*a
    % At the grip limit: F = mu_s*Nr and a = F/m
    % -> F = mu_s*(Wr0 + (h/L)*F) -> F = mu_s*Wr0 / (1 - mu_s*h/L)
    F_trac(k) = mu_s*Wr0/(1 - mu_s*h_cg/L);
    % but can't exceed the fource that would lift the front wheels
    F_trac(k) = min(F_trac(k), m*a_wheelie);


    % ---- 3. Decide drive force ----
    if tractionControl 
        % only use as much motor as the tires can take -> no burnout
        F = min(F_motor(k), F_trac(k));
    else
        if F_motor(k) > F_trac(k)
            % Tires break loose: force drops to sliding friction
            slipping(k) = true;
            F = mu_k*Wr0/(1 - mu_k*h_cg/L);
            F = min(F, m*a_wheelie);
        else
            F = F_motor(k);
        end
    end

    % ---- 4. Equations of motion ----
    a(k) = F/m;
    dW = (h_cg/L)*m*a(k); % load moved front -> rear [N]
    frontPct(k) = 100*(Wf0 - dW)/W;

    % Motor power actually used (shaft), and electrical draw
    if slipping(k)
        P_mech(k) = T_avail*omegaMotor; % wheels spinning, motor at full torque
    else
        P_mech(k) = (F*r/(gearRatio*eta_drive))*omegaMotor;
    end
    P_elec(k) = P_mech(k)/eta_motor;


    % ---- 5. Stop condition ----
    if x(k) >= trackLength || v(k) >= targetSpeed || k == N
        break
    end


    % ---- 6. Forward Euler step ----
    t(k+1) = t(k) + dt;
    v(k+1) = v(k) + a(k)*dt;
    x(k+1) = x(k) + v(k)*dt;
    k = k + 1;
end

% Trim unused preallocated space
t = t(1:k);
x = x(1:k);
v = v(1:k);
a = a(1:k);
frontPct = frontPct(1:k);
P_mech = P_mech(1:k);
P_elec = P_elec(1:k);
F_trac = F_trac(1:k);
F_motor = F_motor(1:k);
slipping = slipping(1:k);


%% RESULTS
results = table(t, x, v, frontPct, a, P_mech, P_elec, ...
    'VariableNames', {'time_s', 'position_m', 'velocity_mps', ...
    'frontWeight_pct', 'accel_mps2', 'motorPower_W', 'elecPower_W'});

% where the car switches from grip-limited to power-limited 
iSwitch = find(F_motor < F_trac, 1);

fprintf('\n===== RESULTS =====\n');
fprintf('Time: %.3f s\n', t(end));
fprintf('Distance: %.2f m\n', x(end));
fprintf('Final Speed: %.2f m/s (%.1f km/h)\n', v(end), v(end)*3.6);
fprintf('Peak Accel: %.2f g\n', max(a)/g);
fprintf('Peak Motor Pwr: %.1f kW\n', max(P_mech)/1e3);
if ~isempty(iSwitch)
    fprintf('Power-limited after t = %.2f s, v = %.1f m/s, x = %.1f m\n', ...
        t(iSwitch), v(iSwitch), x(iSwitch));
else
    fprintf('Traction-limited the whole run. \n');
end
writetable(results, 'accel_results.csv');


%% PLOTS
figure('Name', 'Acceleration Run', 'Position', [100 100 1000 800]);

subplot(3,2,1);
plot(t, x, 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Position [m]'); title('Position');

subplot(3,2,2);
plot(t, v, 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Velocity [m/s]'); title('Velocity');

subplot(3,2,3);
plot(t, a/g, 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Acceleration [g]'); title('Acceleration');

subplot(3,2,4);
plot(t, frontPct, 'LineWidth', 1.5); hold on;
plot(t, frontPct0*ones(size(t)), '--'); grid on;
xlabel('Time [s]'); ylabel('Front Weight [%]'); title('% Weight on Front');
legend('Dynamic', 'Static', 'Location', 'best');

subplot(3,2,5);
plot(t, P_mech/1e3, 'LineWidth', 1.5); hold on;
plot(t, P_elec/1e3, '--', 'LineWidth', 1.2); grid on;
xlabel('Time [s]'); ylabel('Power [kW]'); title(' Motor Power');
legend('Shaft Output', 'Electrical Input', 'Location', 'best');

subplot(3,2,6);
plot(t, F_motor, 'LineWidth', 1.5); hold on;
plot(t, F_trac, '--', 'LineWidth', 1.5); grid on;
xlabel('Time [s]'); ylabel('Force [N]'); title('Motor vs Tire Limit');
legend('Motor Available', 'Tire Grip Limit', 'Location', 'best');

if exist('OCTAVE_VERSION', 'builtin') == 0
    sgtitle(sprintf('Acceleration Run: %.0f m in %.3f s', x(end), t(end)));
end
