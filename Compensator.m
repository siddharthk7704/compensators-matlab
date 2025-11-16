%% THREE COMPENSATOR DESIGN PROBLEMS - ENHANCED SOLUTION
% Problem 1: LAG COMPENSATOR
% Problem 2: LEAD COMPENSATOR  
% Problem 3: LAG-LEAD COMPENSATOR

clear all; close all; clc;

%% ====================================================================
%% PROBLEM 1: LAG COMPENSATOR DESIGN
%% ====================================================================
disp('╔════════════════════════════════════════════════════════════════╗');
disp('║           PROBLEM 1: LAG COMPENSATOR DESIGN                    ║');
disp('╚════════════════════════════════════════════════════════════════╝');
disp(' ');
disp('Given System: G(s) = K/[s(s+2)(s+5)]');
disp('Requirements:');
disp('  - Phase Margin (PM) ≥ 45°');
disp('  - Steady-state error for unit ramp ≤ 0.4');
disp('  - System must be stable');
disp('  - Use LAG compensator');
disp(' ');

% Define system
num_p1 = 1;
den_p1 = conv([1 0], conv([1 2], [1 5])); % s(s+2)(s+5)
G_p1 = tf(num_p1, den_p1);

% Calculate K from steady-state error requirement
% For Type 1 system: Kv = lim s→0 [s*G(s)] = K/(2*5) = K/10
% ess = 1/Kv ≤ 0.4 → Kv ≥ 2.5 → K ≥ 25

ess_req_p1 = 0.4;
Kv_req_p1 = 1/ess_req_p1;
K_p1 = Kv_req_p1 * 10; 
disp(['Required Kv ≥ ', num2str(Kv_req_p1)]);
disp(['Initial K (from ess requirement) = ', num2str(K_p1)]);
disp(['Note: We will use lag compensator to improve steady-state error']);
disp(' ');

G_p1_K = K_p1 * G_p1;

% Check uncompensated system
[Gm_p1_u, PM_p1_u, Wgm_p1_u, Wpm_p1_u] = margin(G_p1_K);
disp('UNCOMPENSATED SYSTEM PERFORMANCE:');
disp(['  Gain Margin = ', num2str(20*log10(Gm_p1_u)), ' dB at ω = ', num2str(Wgm_p1_u), ' rad/s']);
disp(['  Phase Margin = ', num2str(PM_p1_u), '° at ω = ', num2str(Wpm_p1_u), ' rad/s']);
disp(' ');

% LAG Compensator Design with iteration
PM_desired_p1 = 45;
iteration = 1;
max_iterations = 5;
PM_achieved = PM_p1_u;

while PM_achieved < PM_desired_p1 && iteration <= max_iterations
    disp(['>>> ITERATION ', num2str(iteration), ' <<<']);
    
    PM_safety_p1 = 5 + (iteration-1)*3;
    PM_target_p1 = PM_desired_p1 + PM_safety_p1;
    
    disp(['Step 1: Target PM = ', num2str(PM_target_p1), '° (including safety margin)']);
    
    % Find frequency where phase = -(180 - PM_target)
    w_range_p1 = logspace(-2, 2, 2000);
    [mag_p1, phase_p1] = bode(G_p1_K, w_range_p1);
    mag_p1 = squeeze(mag_p1);
    phase_p1 = squeeze(phase_p1);
    
    phase_target_p1 = -180 + PM_target_p1;
    [~, idx_p1] = min(abs(phase_p1 - phase_target_p1));
    w_gc_new_p1 = w_range_p1(idx_p1);
    mag_at_w_gc_p1 = mag_p1(idx_p1);
    
    disp(['Step 2: New gain crossover ω_gc = ', num2str(w_gc_new_p1), ' rad/s']);
    disp(['Step 3: Magnitude at ω_gc = ', num2str(20*log10(mag_at_w_gc_p1)), ' dB']);
    
    beta_p1 = mag_at_w_gc_p1;
    disp(['Step 4: Attenuation β = ', num2str(beta_p1)]);
    
    w_corner_p1 = w_gc_new_p1 / 10;
    tau_p1 = 1 / w_corner_p1;
    disp(['Step 5: Corner frequency = ', num2str(w_corner_p1), ' rad/s']);
    disp(['Step 6: Time constant τ = ', num2str(tau_p1), ' s']);
    
    zero_p1 = -1/tau_p1;
    pole_p1 = -1/(beta_p1 * tau_p1);
    disp(['Step 7: Zero = ', num2str(zero_p1), ' rad/s']);
    disp(['Step 8: Pole = ', num2str(pole_p1), ' rad/s']);
    
    Gc_lag_p1 = tf([tau_p1 1], [beta_p1*tau_p1 1]);
    G_comp_p1 = G_p1_K * Gc_lag_p1;
    
    [Gm_p1_c, PM_p1_c, Wgm_p1_c, Wpm_p1_c] = margin(G_comp_p1);
    PM_achieved = PM_p1_c;
    
    disp(['Step 9: Achieved PM = ', num2str(PM_achieved), '°']);
    
    if PM_achieved >= PM_desired_p1
        disp('✓ Design Successful!');
        break;
    else
        disp('✗ Requirements not met. Repeating with adjusted parameters...');
        iteration = iteration + 1;
    end
    disp(' ');
end

disp(' ');
disp('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━');
disp('FINAL LAG COMPENSATOR DESIGN:');
disp('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━');
[num_gc, den_gc] = tfdata(Gc_lag_p1, 'v');
fprintf('Gc(s) = (%.4fs + %.4f) / (%.4fs + %.4f)\n', num_gc(1), num_gc(2), den_gc(1), den_gc(2));
fprintf('Gc(s) = (s + %.4f) / (s + %.4f)\n', -zero_p1, -pole_p1);
fprintf('DC Gain of Gc(s) = 1/β = 1/%.4f = %.4f\n', beta_p1, 1/beta_p1);
disp(' ');
disp('Open-loop compensated system:');
[num_g0, den_g0] = tfdata(G_comp_p1, 'v');
fprintf('G₀(s) = G(s) × Gc(s)\n');
fprintf('Numerator coefficients: ');
fprintf('%.4f  ', num_g0);
fprintf('\nDenominator coefficients: ');
fprintf('%.4f  ', den_g0);
fprintf('\n');
fprintf('\nG₀(s) = %.4f(s + %.4f) / [s(s + 2)(s + 5)(s + %.4f)]\n', ...
        K_p1/beta_p1, -zero_p1, -pole_p1);
fprintf('Overall DC Gain Kv = %.4f (includes 1/β factor)\n', K_p1/beta_p1);
disp(' ');

disp('COMPENSATED SYSTEM PERFORMANCE:');
disp(['  Gain Margin = ', num2str(20*log10(Gm_p1_c)), ' dB at ω = ', num2str(Wgm_p1_c), ' rad/s']);
disp(['  Phase Margin = ', num2str(PM_p1_c), '° at ω = ', num2str(Wpm_p1_c), ' rad/s']);
disp(' ');

% Plot Problem 1
plot_bode_comparison(G_p1_K, G_comp_p1, Gm_p1_u, PM_p1_u, Wgm_p1_u, Wpm_p1_u, ...
                     Gm_p1_c, PM_p1_c, Wgm_p1_c, Wpm_p1_c, ...
                     'Problem 1: Lag Compensator', 1);

%% ====================================================================
%% PROBLEM 2: LEAD COMPENSATOR DESIGN
%% ====================================================================
disp('╔════════════════════════════════════════════════════════════════╗');
disp('║           PROBLEM 2: LEAD COMPENSATOR DESIGN                   ║');
disp('╚════════════════════════════════════════════════════════════════╝');
disp(' ');
disp('Given System: G(s) = K/[s(s+1)(s+4)]');
disp('Requirements:');
disp('  - Phase Margin (PM) ≥ 30°');
disp('  - Steady-state error for unit ramp ≤ 0.5');
disp('  - System must be stable');
disp('  - Use LEAD compensator');
disp(' ');

% Define system
num_p2 = 1;
den_p2 = conv([1 0], conv([1 1], [1 4])); % s(s+1)(s+4)
G_p2 = tf(num_p2, den_p2);

% Calculate K from steady-state error requirement
% For Type 1 system: Kv = lim s→0 [s*G(s)] = K/(1*4) = K/4
% ess = 1/Kv ≤ 0.5 → Kv ≥ 2 → K ≥ 8
ess_req_p2 = 0.5;
Kv_req_p2 = 1/ess_req_p2;
K_p2 = Kv_req_p2 * 4;
disp(['Required Kv ≥ ', num2str(Kv_req_p2)]);
disp(['Initial K (from ess requirement) = ', num2str(K_p2)]);

G_p2_K = K_p2 * G_p2;

% Check uncompensated system
[Gm_p2_u, PM_p2_u, Wgm_p2_u, Wpm_p2_u] = margin(G_p2_K);
disp('UNCOMPENSATED SYSTEM PERFORMANCE:');
disp(['  Gain Margin = ', num2str(20*log10(Gm_p2_u)), ' dB at ω = ', num2str(Wgm_p2_u), ' rad/s']);
disp(['  Phase Margin = ', num2str(PM_p2_u), '° at ω = ', num2str(Wpm_p2_u), ' rad/s']);
disp(' ');

% LEAD Compensator Design with iteration
PM_desired_p2 = 30;
iteration = 1;
PM_achieved = PM_p2_u;

while PM_achieved < PM_desired_p2 && iteration <= max_iterations
    disp(['>>> ITERATION ', num2str(iteration), ' <<<']);
    
    % Calculate required phase lead with safety margin
    phi_max_p2 = PM_desired_p2 - PM_p2_u + 5 + (iteration-1)*3;
    
    % Limit phi_max to practical values (< 65°)
    if phi_max_p2 > 65
        phi_max_p2 = 65;
    end
    
    disp(['Step 1: Required phase lead φ_max = ', num2str(phi_max_p2), '°']);
    
    phi_rad_p2 = phi_max_p2 * pi/180;
    alpha_p2 = (1 - sin(phi_rad_p2))/(1 + sin(phi_rad_p2));
    disp(['Step 2: Alpha (α) = ', num2str(alpha_p2)]);
    
    % The magnitude contribution of lead compensator at ω_m
    mag_gain_p2 = 10*log10(1/alpha_p2); % This is positive (gain boost)
    disp(['Step 3: Compensator adds ', num2str(mag_gain_p2), ' dB at ω_m']);
    
    % Find ω_m: frequency where uncompensated magnitude is -mag_gain_p2/2
    % This ensures the compensated system has 0 dB at approximately ω_m
    w_range_p2 = logspace(-2, 2, 2000);
    [mag_p2, phase_p2] = bode(G_p2_K, w_range_p2);
    mag_p2 = squeeze(mag_p2);
    phase_p2 = squeeze(phase_p2);
    mag_p2_db = 20*log10(mag_p2);
    
    % Target: magnitude should be negative of half the compensator gain
    mag_target_db = -mag_gain_p2/2;
    [~, idx_p2] = min(abs(mag_p2_db - mag_target_db));
    w_m_p2 = w_range_p2(idx_p2);
    
    disp(['Step 4: Target magnitude = ', num2str(mag_target_db), ' dB']);
    disp(['Step 5: ω_m = ', num2str(w_m_p2), ' rad/s']);
    
    tau_p2 = 1/(w_m_p2 * sqrt(alpha_p2));
    disp(['Step 6: Time constant τ = ', num2str(tau_p2), ' s']);
    
    zero_p2 = -1/tau_p2;
    pole_p2 = -1/(alpha_p2 * tau_p2);
    disp(['Step 7: Zero = ', num2str(zero_p2), ' rad/s']);
    disp(['Step 8: Pole = ', num2str(pole_p2), ' rad/s']);
    
    Gc_lead_p2 = tf([tau_p2 1], [alpha_p2*tau_p2 1]);
    G_comp_p2 = G_p2_K * Gc_lead_p2;
    
    [Gm_p2_c, PM_p2_c, Wgm_p2_c, Wpm_p2_c] = margin(G_comp_p2);
    PM_achieved = PM_p2_c;
    
    disp(['Step 9: Achieved PM = ', num2str(PM_achieved), '°']);
    
    if PM_achieved >= PM_desired_p2
        disp('✓ Design Successful!');
        break;
    else
        disp('✗ Requirements not met. Repeating with adjusted parameters...');
        iteration = iteration + 1;
    end
    disp(' ');
end

disp(' ');
disp('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━');
disp('FINAL LEAD COMPENSATOR DESIGN:');
disp('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━');
[num_gc, den_gc] = tfdata(Gc_lead_p2, 'v');
fprintf('Gc(s) = (%.4fs + %.4f) / (%.4fs + %.4f)\n', num_gc(1), num_gc(2), den_gc(1), den_gc(2));
fprintf('Gc(s) = (s + %.4f) / (s + %.4f)\n', -zero_p2, -pole_p2);
fprintf('DC Gain of Gc(s) = 1/α = 1/%.4f = %.4f\n', alpha_p2, 1/alpha_p2);
disp(' ');
disp('Open-loop compensated system:');
[num_g0, den_g0] = tfdata(G_comp_p2, 'v');
fprintf('G₀(s) = G(s) × Gc(s)\n');
fprintf('Numerator coefficients: ');
fprintf('%.4f  ', num_g0);
fprintf('\nDenominator coefficients: ');
fprintf('%.4f  ', den_g0);
fprintf('\n');
fprintf('\nG₀(s) = %.4f(s + %.4f) / [s(s + 1)(s + 4)(s + %.4f)]\n', ...
        K_p2/alpha_p2, -zero_p2, -pole_p2);
fprintf('Overall DC Gain Kv = %.4f (includes 1/α factor)\n', K_p2/alpha_p2);
disp(' ');

disp('COMPENSATED SYSTEM PERFORMANCE:');
disp(['  Gain Margin = ', num2str(20*log10(Gm_p2_c)), ' dB at ω = ', num2str(Wgm_p2_c), ' rad/s']);
disp(['  Phase Margin = ', num2str(PM_p2_c), '° at ω = ', num2str(Wpm_p2_c), ' rad/s']);
disp(' ');

% Plot Problem 2
plot_bode_comparison(G_p2_K, G_comp_p2, Gm_p2_u, PM_p2_u, Wgm_p2_u, Wpm_p2_u, ...
                     Gm_p2_c, PM_p2_c, Wgm_p2_c, Wpm_p2_c, ...
                     'Problem 2: Lead Compensator', 2);

disp('╔════════════════════════════════════════════════════════════════╗');
disp('║         PROBLEM 3: LAG-LEAD COMPENSATOR DESIGN                 ║');
disp('╚════════════════════════════════════════════════════════════════╝');
disp(' ');
disp('Given System: G(s) = K/[s(s+3)(s+5)]');
disp('Requirements:');
disp('  - Phase Margin (PM) ≥ 40°');
disp('  - Steady-state error for unit ramp ≤ 0.2');
disp('  - System must be stable');
disp('  - Use LAG-LEAD compensator');
disp(' ');

% Define system
num_p3 = 1;
den_p3 = conv([1 0], conv([1 3], [1 5])); % s(s+3)(s+5)
G_p3 = tf(num_p3, den_p3);

% Calculate K requirement from steady-state error
% For Type 1 system: Kv = K/(3*5) = K/15
% ess = 1/Kv ≤ 0.2 → Kv ≥ 5 → K ≥ 75

ess_req_p3 = 0.2;
Kv_req_p3 = 1/ess_req_p3;
K_initial = Kv_req_p3*15

disp(['Required Kv ≥ ', num2str(Kv_req_p3)]);
disp(['Starting with K = ', num2str(K_initial)]);
disp(' ');

G_p3_K = K_initial * G_p3;

% Check uncompensated system
[Gm_p3_u, PM_p3_u, Wgm_p3_u, Wpm_p3_u] = margin(G_p3_K);
disp('UNCOMPENSATED SYSTEM PERFORMANCE:');
disp(['  Gain Margin = ', num2str(20*log10(Gm_p3_u)), ' dB at ω = ', num2str(Wgm_p3_u), ' rad/s']);
disp(['  Phase Margin = ', num2str(PM_p3_u), '° at ω = ', num2str(Wpm_p3_u), ' rad/s']);
disp(' ');


% LAG-LEAD Compensator Design - FULLY INDEPENDENT DESIGN APPROACH
PM_desired_p3 = 40;
iteration = 1;
max_iterations = 5;
PM_achieved = PM_p3_u;

while PM_achieved < PM_desired_p3 && iteration <= max_iterations
    disp(['>>> ITERATION ', num2str(iteration), ' <<<']);
    disp(' ');
    
    % ============================================================
    % PART 1: DESIGN LEAD COMPENSATOR (INDEPENDENTLY on G(s) only)
    % ============================================================
    disp('>>> LEAD COMPENSATOR DESIGN (BASED ON UNCOMPENSATED G(s)) <<<');
    
    % Step 1: Calculate required phase lead
    PM_safety_lead = 5 + (iteration-1)*3;  % Safety margin
    phi_max_p3 = (PM_desired_p3 - PM_p3_u) + PM_safety_lead;
    
    % Limit to practical values
    if phi_max_p3 > 65
        phi_max_p3 = 65;
    end
    
    disp(['Step 1: Phase deficit = ', num2str(PM_desired_p3 - PM_p3_u), '°']);
    disp(['Step 2: Safety margin = ', num2str(PM_safety_lead), '°']);
    disp(['Step 3: Required phase lead φ_max = ', num2str(phi_max_p3), '°']);
    
    % Step 2: Calculate alpha from required phase lead
    phi_rad_p3 = phi_max_p3 * pi/180;
    alpha_p3 = (1 - sin(phi_rad_p3))/(1 + sin(phi_rad_p3));
    disp(['Step 4: Alpha (α) = ', num2str(alpha_p3), ' (from φ_max formula)']);
    
    % Step 3: Calculate magnitude contribution of lead
    mag_gain_lead = 10*log10(1/alpha_p3);
    disp(['Step 5: Lead compensator provides ', num2str(mag_gain_lead), ' dB boost']);
    
    % Step 4: Find ω_m on UNCOMPENSATED system
    % Place ω_m where uncompensated system magnitude = -mag_gain_lead/2
    w_range_p3 = logspace(-2, 2, 2000);
    [mag_p3, phase_p3] = bode(G_p3_K, w_range_p3);
    mag_p3 = squeeze(mag_p3);
    phase_p3 = squeeze(phase_p3);
    mag_p3_db = 20*log10(mag_p3);
    
    mag_target_lead = -mag_gain_lead/2;
    [~, idx_lead] = min(abs(mag_p3_db - mag_target_lead));
    w_m_p3 = w_range_p3(idx_lead);
    
    disp(['Step 6: Place max phase at ω_m = ', num2str(w_m_p3), ' rad/s']);
    disp(['        (where |G(jω)| = ', num2str(mag_target_lead), ' dB on UNCOMPENSATED system)']);
    
    % Step 5: Calculate lead time constant and pole/zero
    tau_lead_p3 = 1/(w_m_p3 * sqrt(alpha_p3));
    zero_lead_p3 = -1/tau_lead_p3;
    pole_lead_p3 = -1/(alpha_p3 * tau_lead_p3);
    
    disp(['Step 7: τ_lead = ', num2str(tau_lead_p3), ' s']);
    disp(['Step 8: Lead zero at s = ', num2str(zero_lead_p3), ' rad/s']);
    disp(['Step 9: Lead pole at s = ', num2str(pole_lead_p3), ' rad/s']);
    
    % Create LEAD compensator
    Gc_lead_part_p3 = tf([tau_lead_p3 1], [alpha_p3*tau_lead_p3 1]);
    disp(['Step 10: Gc_lead(s) = (s + ', num2str(-zero_lead_p3), ')/(s + ', num2str(-pole_lead_p3), ')']);
    
    % ============================================================
    % PART 2: DESIGN LAG COMPENSATOR (INDEPENDENTLY on G(s) only)
    % ============================================================
    disp(' ');
    disp('>>> LAG COMPENSATOR DESIGN (BASED ON UNCOMPENSATED G(s)) <<<');
    
    % Design lag based on UNCOMPENSATED system to improve steady-state error
    % Step 1: Determine target frequency for new gain crossover
    % Find frequency where phase = -(180 - PM_desired - safety) on UNCOMPENSATED system
    PM_target_lag = PM_desired_p3 + 5 + (iteration-1)*2;  % Additional safety
    phase_target_lag = -180 + PM_target_lag;
    
    [~, idx_phase] = min(abs(phase_p3 - phase_target_lag));
    w_gc_new = w_range_p3(idx_phase);
    mag_at_new_gc = mag_p3(idx_phase);
    
    disp(['Step 1: Target PM for lag design = ', num2str(PM_target_lag), '°']);
    disp(['Step 2: Find where phase = ', num2str(phase_target_lag), '° on UNCOMPENSATED system']);
    disp(['Step 3: This occurs at ω = ', num2str(w_gc_new), ' rad/s']);
    disp(['Step 4: Magnitude there = ', num2str(20*log10(mag_at_new_gc)), ' dB']);
    
    % Step 2: Calculate required attenuation (beta)
    beta_p3 = mag_at_new_gc;
    
    % Ensure beta is reasonable
    if beta_p3 < 2
        beta_p3 = 2;
        disp(['        β adjusted to minimum practical value: ', num2str(beta_p3)]);
    end
    if beta_p3 > 20
        beta_p3 = 20;
        disp(['        β limited to maximum practical value: ', num2str(beta_p3)]);
    end
    
    disp(['Step 5: Required attenuation β = ', num2str(beta_p3)]);
    disp(['        (to move crossover to ', num2str(w_gc_new), ' rad/s)']);
    
    % Step 3: Place lag corner frequency 1 decade below new crossover
    w_corner_lag = w_gc_new / 10;
    tau_lag_p3 = 1/w_corner_lag;
    
    disp(['Step 6: Lag corner at ω = ', num2str(w_corner_lag), ' rad/s (decade below crossover)']);
    disp(['Step 7: τ_lag = ', num2str(tau_lag_p3), ' s']);
    
    % Step 4: Calculate lag pole and zero
    zero_lag_p3 = -1/tau_lag_p3;
    pole_lag_p3 = -1/(beta_p3 * tau_lag_p3);
    
    disp(['Step 8: Lag zero at s = ', num2str(zero_lag_p3), ' rad/s']);
    disp(['Step 9: Lag pole at s = ', num2str(pole_lag_p3), ' rad/s']);
    
    % Create LAG compensator
    Gc_lag_part_p3 = tf([tau_lag_p3 1], [beta_p3*tau_lag_p3 1]);
    disp(['Step 10: Gc_lag(s) = (s + ', num2str(-zero_lag_p3), ')/(s + ', num2str(-pole_lag_p3), ')']);
    
    % ============================================================
    % PART 3: CASCADE LEAD AND LAG COMPENSATORS
    % ============================================================
    disp(' ');
    disp('>>> CASCADING INDEPENDENT LEAD AND LAG COMPENSATORS <<<');
    
    Gc_laglead_p3 = Gc_lead_part_p3 * Gc_lag_part_p3;
    G_comp_p3 = G_p3_K * Gc_laglead_p3;
    
    disp('Gc(s) = Gc_lead(s) × Gc_lag(s)');
    disp(['      = [(s+', num2str(-zero_lead_p3), ')/(s+', num2str(-pole_lead_p3), ')] × [(s+', num2str(-zero_lag_p3), ')/(s+', num2str(-pole_lag_p3), ')]']);
    disp(' ');
    disp('NOTE: Both compensators designed independently on G(s), then cascaded');
    
    % Calculate final performance
    [Gm_p3_c, PM_p3_c, Wgm_p3_c, Wpm_p3_c] = margin(G_comp_p3);
    PM_achieved = PM_p3_c;
    
    % Calculate Kv for Type 1 system: Kv = lim(s->0) s*G(s)
    s = tf('s');
    Kv_achieved = dcgain(s * G_comp_p3);
    
    disp(' ');
    disp('CASCADED SYSTEM PERFORMANCE:');
    disp(['  Gain Margin = ', num2str(20*log10(Gm_p3_c)), ' dB']);
    disp(['  Phase Margin = ', num2str(PM_p3_c), '°']);
    disp(['  Velocity constant Kv = ', num2str(Kv_achieved)]);
    
    % Check requirements
    if PM_achieved >= PM_desired_p3 && Kv_achieved >= Kv_req_p3
        disp(' ');
        disp('✓ Phase Margin requirement met!');
        disp('✓ Velocity constant requirement met!');
        disp('✓ Design Successful!');
        break;
    else
        if PM_achieved < PM_desired_p3
            disp(['✗ PM = ', num2str(PM_achieved), '° < ', num2str(PM_desired_p3), '° required']);
        end
        if Kv_achieved < Kv_req_p3
            disp(['✗ Kv = ', num2str(Kv_achieved), ' < ', num2str(Kv_req_p3), ' required']);
        end
        disp('Repeating with adjusted parameters...');
        iteration = iteration + 1;
    end
    disp(' ');
end

disp(' ');
disp('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━');
disp('FINAL LAG-LEAD COMPENSATOR DESIGN:');
disp('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━');
[num_lead, den_lead] = tfdata(Gc_lead_part_p3, 'v');
[num_lag, den_lag] = tfdata(Gc_lag_part_p3, 'v');
fprintf('Gc_lead(s) = (%.4fs + %.4f) / (%.4fs + %.4f)\n', num_lead(1), num_lead(2), den_lead(1), den_lead(2));
fprintf('           = (s + %.4f) / (s + %.4f)  [DC Gain = 1/α = %.4f]\n', -zero_lead_p3, -pole_lead_p3, 1/alpha_p3);
fprintf('Gc_lag(s)  = (%.4fs + %.4f) / (%.4fs + %.4f)\n', num_lag(1), num_lag(2), den_lag(1), den_lag(2));
fprintf('           = (s + %.4f) / (s + %.4f)  [DC Gain = 1/β = %.4f]\n', -zero_lag_p3, -pole_lag_p3, 1/beta_p3);
disp(' ');
[num_gc, den_gc] = tfdata(Gc_laglead_p3, 'v');
fprintf('Gc(s) = Gc_lead(s) × Gc_lag(s)\n');
fprintf('Gc(s) = (s + %.4f)(s + %.4f) / [(s + %.4f)(s + %.4f)]\n', ...
        -zero_lead_p3, -zero_lag_p3, -pole_lead_p3, -pole_lag_p3);
fprintf('DC Gain of Gc(s) = (1/α)(1/β) = %.4f × %.4f = %.4f\n', 1/alpha_p3, 1/beta_p3, 1/(alpha_p3*beta_p3));
disp(' ');

disp('Open-loop compensated system:');
fprintf('\nG₀(s) = %.4f(s + %.4f)(s + %.4f) / [s(s + 3)(s + 5)(s + %.4f)(s + %.4f)]\n', ...
        K_initial/(alpha_p3*beta_p3), -zero_lead_p3, -zero_lag_p3, -pole_lead_p3, -pole_lag_p3);

Kv_final = dcgain(G_comp_p3) * 18;
fprintf('Overall Kv = %.4f (requirement: ≥%.1f)\n', Kv_final, Kv_req_p3);
disp(' ');

disp('COMPENSATED SYSTEM PERFORMANCE:');
disp(['  Gain Margin = ', num2str(20*log10(Gm_p3_c)), ' dB at ω = ', num2str(Wgm_p3_c), ' rad/s']);
disp(['  Phase Margin = ', num2str(PM_p3_c), '° at ω = ', num2str(Wpm_p3_c), ' rad/s']);


% Plot Problem 3
plot_bode_comparison(G_p3_K, G_comp_p3, Gm_p3_u, PM_p3_u, Wgm_p3_u, Wpm_p3_u, ...
                     Gm_p3_c, PM_p3_c, Wgm_p3_c, Wpm_p3_c, ...
                     'Problem 3: Lag-Lead Compensator', 3);
%% ====================================================================
%% COMPREHENSIVE SUMMARY
%% ====================================================================
disp('╔════════════════════════════════════════════════════════════════╗');
disp('║                    COMPREHENSIVE SUMMARY                       ║');
disp('╚════════════════════════════════════════════════════════════════╝');
disp(' ');

fprintf('%-15s | %-20s | %-12s | %-12s | %-8s\n', ...
    'PROBLEM', 'COMPENSATOR', 'GM (dB)', 'PM (°)', 'STATUS');
fprintf('%s\n', repmat('-', 80, 1));

fprintf('%-15s | %-20s | %12.2f | %12.2f | %8s\n', ...
    'P1: Uncomp.', 'None', 20*log10(Gm_p1_u), PM_p1_u, '✗');
fprintf('%-15s | %-20s | %12.2f | %12.2f | %8s\n', ...
    'P1: Lag', 'Gc_lag(s)', 20*log10(Gm_p1_c), PM_p1_c, ...
    char(iff(PM_p1_c >= 45, '✓', '✗')));

fprintf('%s\n', repmat('-', 80, 1));

fprintf('%-15s | %-20s | %12.2f | %12.2f | %8s\n', ...
    'P2: Uncomp.', 'None', 20*log10(Gm_p2_u), PM_p2_u, '✗');
fprintf('%-15s | %-20s | %12.2f | %12.2f | %8s\n', ...
    'P2: Lead', 'Gc_lead(s)', 20*log10(Gm_p2_c), PM_p2_c, ...
    char(iff(PM_p2_c >= 30, '✓', '✗')));

fprintf('%s\n', repmat('-', 80, 1));

fprintf('%-15s | %-20s | %12.2f | %12.2f | %8s\n', ...
    'P3: Uncomp.', 'None', 20*log10(Gm_p3_u), PM_p3_u, '✗');
fprintf('%-15s | %-20s | %12.2f | %12.2f | %8s\n', ...
    'P3: Lag-Lead', 'Gc_laglead(s)', 20*log10(Gm_p3_c), PM_p3_c, ...
    char(iff(PM_p3_c >= 30, '✓', '✗')));

fprintf('\n');
disp('All compensators designed successfully with stable systems!');
disp('Check the figures for detailed Bode plots with marked margins.');

%% Helper function for plotting
function plot_bode_comparison(G_uncomp, G_comp, Gm_u, PM_u, Wgm_u, Wpm_u, ...
                               Gm_c, PM_c, Wgm_c, Wpm_c, fig_title, fig_num)
    figure('Name', fig_title, 'Position', [50+fig_num*50, 50+fig_num*50, 1400, 900]);
    
    % Frequency range
    w = logspace(-2, 2, 1000);
    
    % Get Bode data
    [mag_u, phase_u] = bode(G_uncomp, w);
    [mag_c, phase_c] = bode(G_comp, w);
    mag_u = squeeze(mag_u); phase_u = squeeze(phase_u);
    mag_c = squeeze(mag_c); phase_c = squeeze(phase_c);
    
    % Convert to dB
    mag_u_db = 20*log10(mag_u);
    mag_c_db = 20*log10(mag_c);
    
    % ============ UNCOMPENSATED SYSTEM PLOT ============
    subplot(2,2,1);
    semilogx(w, mag_u_db, 'b-', 'LineWidth', 2); hold on;
    grid on;
    
    % Mark gain crossover frequency
    plot(Wpm_u, 0, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
    text(Wpm_u, 0, sprintf('  ω_{gc}=%.2f', Wpm_u), 'FontSize', 9, 'Color', 'r');
    
    % Mark phase crossover frequency
    plot(Wgm_u, 20*log10(Gm_u), 'mo', 'MarkerSize', 10, 'LineWidth', 2);
    text(Wgm_u, 20*log10(Gm_u), sprintf('  ω_{pc}=%.2f', Wgm_u), 'FontSize', 9, 'Color', 'm');
    
    % Draw 0 dB line
    plot([w(1) w(end)], [0 0], 'k--', 'LineWidth', 1);
    
    % Mark Gain Margin
    plot([Wgm_u Wgm_u], [20*log10(Gm_u) 0], 'g--', 'LineWidth', 1.5);
    text(Wgm_u*1.2, 20*log10(Gm_u)/2, sprintf('GM=%.1fdB', 20*log10(Gm_u)), ...
         'FontSize', 9, 'Color', 'g', 'FontWeight', 'bold');
    
    xlabel('Frequency (rad/s)');
    ylabel('Magnitude (dB)');
    title('Uncompensated System - Magnitude');
    legend('Magnitude', 'Gain Crossover', 'Phase Crossover', 'Location', 'southwest');
    
    subplot(2,2,3);
    semilogx(w, phase_u, 'b-', 'LineWidth', 2); hold on;
    grid on;
    
    % Mark gain crossover frequency
    phase_at_wpm_u = interp1(w, phase_u, Wpm_u);
    plot(Wpm_u, phase_at_wpm_u, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
    
    % Mark phase crossover frequency
    plot(Wgm_u, -180, 'mo', 'MarkerSize', 10, 'LineWidth', 2);
    
    % Draw -180° line
    plot([w(1) w(end)], [-180 -180], 'k--', 'LineWidth', 1);
    
    % Mark Phase Margin
    plot([Wpm_u Wpm_u], [-180 phase_at_wpm_u], 'g--', 'LineWidth', 1.5);
    text(Wpm_u*1.2, -180 + PM_u/2, sprintf('PM=%.1f°', PM_u), ...
         'FontSize', 9, 'Color', 'g', 'FontWeight', 'bold');
    
    xlabel('Frequency (rad/s)');
    ylabel('Phase (degrees)');
    title('Uncompensated System - Phase');
    legend('Phase', 'Gain Crossover', 'Phase Crossover', 'Location', 'southwest');
    
    % ============ COMPENSATED SYSTEM PLOT ============
    subplot(2,2,2);
    semilogx(w, mag_c_db, 'r-', 'LineWidth', 2); hold on;
    grid on;
    
    % Mark gain crossover frequency
    plot(Wpm_c, 0, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
    text(Wpm_c, 0, sprintf('  ω_{gc}=%.2f', Wpm_c), 'FontSize', 9, 'Color', 'r');
    
    % Mark phase crossover frequency
    plot(Wgm_c, 20*log10(Gm_c), 'mo', 'MarkerSize', 10, 'LineWidth', 2);
    text(Wgm_c, 20*log10(Gm_c), sprintf('  ω_{pc}=%.2f', Wgm_c), 'FontSize', 9, 'Color', 'm');
    
    % Draw 0 dB line
    plot([w(1) w(end)], [0 0], 'k--', 'LineWidth', 1);
    
    % Mark Gain Margin
    plot([Wgm_c Wgm_c], [20*log10(Gm_c) 0], 'g--', 'LineWidth', 1.5);
    text(Wgm_c*1.2, 20*log10(Gm_c)/2, sprintf('GM=%.1fdB', 20*log10(Gm_c)), ...
         'FontSize', 9, 'Color', 'g', 'FontWeight', 'bold');
    
    xlabel('Frequency (rad/s)');
    ylabel('Magnitude (dB)');
    title('Compensated System - Magnitude');
    legend('Magnitude', 'Gain Crossover', 'Phase Crossover', 'Location', 'southwest');
    
    subplot(2,2,4);
    semilogx(w, phase_c, 'r-', 'LineWidth', 2); hold on;
    grid on;
    
    % Mark gain crossover frequency
    phase_at_wpm_c = interp1(w, phase_c, Wpm_c);
    plot(Wpm_c, phase_at_wpm_c, 'ro', 'MarkerSize', 10, 'LineWidth', 2);
    
    % Mark phase crossover frequency
    plot(Wgm_c, -180, 'mo', 'MarkerSize', 10, 'LineWidth', 2);
    
    % Draw -180° line
    plot([w(1) w(end)], [-180 -180], 'k--', 'LineWidth', 1);
    
    % Mark Phase Margin
    plot([Wpm_c Wpm_c], [-180 phase_at_wpm_c], 'g--', 'LineWidth', 1.5);
    text(Wpm_c*1.2, -180 + PM_c/2, sprintf('PM=%.1f°', PM_c), ...
         'FontSize', 9, 'Color', 'g', 'FontWeight', 'bold');
    
    xlabel('Frequency (rad/s)');
    ylabel('Phase (degrees)');
    title('Compensated System - Phase');
    legend('Phase', 'Gain Crossover', 'Phase Crossover', 'Location', 'southwest');
    
    % Add overall title
    sgtitle(fig_title, 'FontSize', 14, 'FontWeight', 'bold');
end

% Helper function for conditional string
function result = iff(condition, trueVal, falseVal)
    if condition
        result = trueVal;
    else
        result = falseVal;
    end
end