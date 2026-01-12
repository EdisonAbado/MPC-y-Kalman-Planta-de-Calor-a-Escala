

%% ========================================================================
%% 1. DEFINICIÓN DE OFFSETS (REALIDAD FÍSICA)
%% ========================================================================
% Definimos la temperatura ambiente (Offset) para cada sensor.
% En la práctica, cada sensor puede marcar algo distinto al inicio.
T_amb_1 = 21.0; % Offset Sensor 1 (Ambiente)
T_amb_2 = 23.0; % Offset Sensor 2 (Ambiente, ligeramente distinto)

fprintf('Simulación configurada con Variables de Desviación.\n');
fprintf('Offset T1: %.1f °C | Offset T2: %.1f °C\n', T_amb_1, T_amb_2);

%% ========================================================================
%% 2. ZONA DE TUNING 
%% ========================================================================
% --- A) TUNING DEL FILTRO DE KALMAN ---
q_process_val = 0.1; 
r_sensor_val  = 10;   

% --- B) TUNING DEL CONTROLADOR MPC ---
Np = 60;  
Nc = 3;   

% COSTOS DE ERROR (Q)
weight_error_T1 = 50; 
weight_error_T2 = 10; 

% COSTOS DE ACTUADORES (R)
r_bjt_1  = 0.5;   
r_bjt_2  = 0.5;   
r_fan_1  = 100.0;  
r_fan_2  = 100.0; 

% --- RESTRICCIONES DE SEGURIDAD (0.0 a 1.0) ---
max_pwm_bjt = 0.70; 
max_pwm_fan = 1.00; 

%% ========================================================================
%% 3. DEFINICIÓN DEL SISTEMA Y CONVERSIÓN
%% ========================================================================
Norm_PWM  = 1023.0; 
Norm_Temp = 160.0; 

% --- Funciones de Conversión ---
% NOTA: Estas funciones son solo para escalar magnitudes, 
% NO manejan el offset. El offset se maneja explícitamente en el bucle.
Magnitude_to_Model = @(delta_T) delta_T / Norm_Temp;
Model_to_Magnitude = @(y_norm)  y_norm * Norm_Temp;

% --- Matrices del Modelo (Identificadas en Desviación) ---
% A = [ 0.9964,    0.008386,  -0.03812;
%       0.0006517, 0.9907,    -0.004676;
%       0.0001996, -0.001629,  0.9872 ];
% B = [ 0.006668,  0.04002,   -0.01916,  -0.006993;
%       0.03853,  -0.0188,    -0.02063,   0.01816;
%       0.01526,  -0.003486,  -0.01195,   0.006292 ];
% C = [ 0.03621,   0.1291,     0.1219;
%       0.1171,   -0.08601,    0.1746 ];
% nx = size(A,1); nu = size(B,2); ny = size(C,1);

% --- Matrices del Modelo (Identificadas en Desviación) ---
% Actualizado con resultados N4SID (Fit: ~97.8%)
% --- Matrices del Sistema (sys_est) ---

%Modelo V 2
% A = [  0.9926,   0.002251,  0.002237;
%        0.009429, 0.9877,    0.003699;
%       -0.02458, -0.02485,   0.9815 ];
% 
% B = [ -0.03071,  0.01119,   0.01516,  0.01441;
%        0.03731,  0.002004, -0.02109,  0.04653;
%        0.1593,  -0.2703,   -0.06446, -0.04189 ];
% 
% C = [ -0.2412,   0.1105,   -0.0003363;
%       -0.3617,  -0.08272,  -0.001178 ];

% Ganancia K estimada por N4SID (Referencia)
% Nota: En el script de control, 'dlqe' suele recalcular esto según tu tuning.

% Dimensiones
% nx = size(A,1); nu = size(B,2); ny = size(C,1);

A = sys_est.A;

% Entradas: [PWM_BJT1, PWM_BJT2, PWM_Fan1, PWM_Fan2]
B = sys_est.B;

% Salidas: [Temp1, Temp2]
C = sys_est.C;

% Matriz D (Feedthrough directo - nula en sistemas térmicos típicos)
D = zeros(2, 4);

% Matriz K (Ganancia de perturbación estimada por N4SID)
% Útil si vas a usar el observador por defecto, aunque para MPC
% solemos recalcular el filtro de Kalman (dlqe) usando Q y R de ruido.
K_n4sid = [ -1.254, -1.873;
             2.811, -2.065;
             6.886,  23.01 ];

% Dimensiones del sistema
nx = size(A,1); % Número de estados (3)
nu = size(B,2); % Número de entradas (4)
ny = size(C,1); % Número de salidas (2)
Ts = 1;         % Tiempo de muestreo

%% ========================================================================
%% 4. CÁLCULO KALMAN Y MPC (SETUP)
%% ========================================================================
% Kalman DLQE
Q_KF_MAT = eye(nx) * q_process_val; 
R_KF_MAT = eye(ny) * r_sensor_val;  
[K_kal_calc, P_inf, ~] = dlqe(A, eye(nx), C, Q_KF_MAT, R_KF_MAT);

% Matrices MPC
Q_weight = diag([weight_error_T1, weight_error_T2]);
R_weight = diag([r_bjt_1, r_bjt_2, r_fan_1, r_fan_2]);

% Modelo Aumentado
Aa = [A, zeros(nx, ny); C*A, eye(ny)];
Ba = [B; C*B];
Ca = [zeros(ny, nx), eye(ny)];
nxa = size(Aa,1);

% Predicción (F y Phi)
F = zeros(Np*ny, nxa);
Phi = zeros(Np*ny, Nc*nu);
h = Ca;
for i = 1:Np
    h = h * Aa;
    F((i-1)*ny+1:i*ny, :) = h;
end
v = Ca*Ba;
for i = 1:Np
    for j = 1:Nc
        if i >= j
            Phi((i-1)*ny+1:i*ny, (j-1)*nu+1:j*nu) = v;
        end
    end
    if i < Np, v = Ca * Aa^(i) * Ba; end
end

% Costos H y f
Q_bar = kron(eye(Np), Q_weight);
R_bar = kron(eye(Nc), R_weight);
H = Phi' * Q_bar * Phi + R_bar; 
H = (H + H')/2; 
PHI_T_Q = Phi' * Q_bar;
H_inv = inv(H);

% Restricciones
vec_min = zeros(nu, 1);
vec_max = [max_pwm_bjt; max_pwm_bjt; max_pwm_fan; max_pwm_fan];
M_block = tril(ones(Nc)); 
M_u = kron(M_block, eye(nu));
M = [M_u; -M_u]; 

%% ========================================================================
%% 5. SIMULACIÓN
%% ========================================================================
Samples = 180 * 60; 

% --- Perfil de Referencia ABSOLUTO (°C) ---
Ref_T1 = 20 * ones(1, Samples); 
Ref_T2 = 20 * ones(1, Samples);
Ref_T1(1 : 300) = 20;          Ref_T2(1 : 300) = 20;       
Ref_T1(301 : 1500) = 33.5;     Ref_T2(301 : 1500) = 33.5;  
Ref_T1(1501 : 2700) = 39.7;    Ref_T2(1501 : 2700) = 39.7; 
Ref_T1(2701 : 3900) = 61;      Ref_T2(2701 : 3900) = 61;   
Ref_T1(3901 : 5100) = 80;      Ref_T2(3901 : 5100) = 80;   
Ref_T1(5101 : 6300) = 95;      Ref_T2(5101 : 6300) = 95;   
Ref_T1(6301 : 7500) = 80;      Ref_T2(6301 : 7500) = 30;   
Ref_T1(7501 : 8400) = 40;      Ref_T2(7501 : 8400) = 40;   
Ref_T1(8401 : 9600) = 25;      Ref_T2(8401 : 9600) = 80;   
Ref_T1(9601 : 10200) = 40;     Ref_T2(9601 : 10200) = 40;  
Ref_T1(10201 : 10500) = 45;    Ref_T2(10201 : 10500) = 35; 
Ref_T1(10501 : end) = 25;      Ref_T2(10501 : end) = 25;   

% Inicialización Variables
x_real = zeros(nx,1);   
x_hat  = zeros(nx,1);   
u_prev = zeros(nu,1);   
x_old  = zeros(nx,1); % Necesario inicializar

hist_T_abs_real = zeros(ny, Samples); % Historial Absoluto (°C)
hist_T_abs_est  = zeros(ny, Samples); % Historial Estimado Absoluto
hist_PWM        = zeros(nu, Samples);

for k = 1:Samples
    % --- 1. PROCESAMIENTO DE REFERENCIA (Usuario -> Controlador) ---
    % El usuario pide temperatura Absoluta, pero el modelo trabaja en Desviación.
    % Restamos el Offset ambiental a la referencia.
    
    r_abs_target = [Ref_T1(k); Ref_T2(k)];
    
    r_delta_C_1 = r_abs_target(1) - T_amb_1; % Desviación deseada T1
    r_delta_C_2 = r_abs_target(2) - T_amb_2; % Desviación deseada T2
    
    % Normalizamos la desviación
    r_model = [Magnitude_to_Model(r_delta_C_1); 
               Magnitude_to_Model(r_delta_C_2)];
    
    % --- 2. PLANTA REAL (Generación de Datos Físicos) ---
    w_noise = randn(nx, 1) * 0.0005; 
    x_real = A*x_real + B*u_prev + w_noise;
    
    % La salida 'y_dev_real' es el incremento sobre el ambiente (Delta T)
    v_noise = randn(ny, 1) * (0.5 / Norm_Temp); 
    y_dev_real = C*x_real + v_noise; 
    
    % [SIMULACIÓN DEL SENSOR]: El LM35 lee Temperatura Absoluta
    % T_sensor = Delta_T + T_ambiente
    y_sensor_abs_1 = Model_to_Magnitude(y_dev_real(1)) + T_amb_1;
    y_sensor_abs_2 = Model_to_Magnitude(y_dev_real(2)) + T_amb_2;
    
    % --- 3. MICROCONTROLADOR (Procesamiento de Lectura) ---
    % Esto es lo que hace el código C: Leer Absoluto -> Restar Offset
    y_input_ctrl_1 = y_sensor_abs_1 - T_amb_1;
    y_input_ctrl_2 = y_sensor_abs_2 - T_amb_2;
    
    % Normalizar para Kalman/MPC
    y_meas_norm = [Magnitude_to_Model(y_input_ctrl_1);
                   Magnitude_to_Model(y_input_ctrl_2)];
    
    % --- 4. OBSERVADOR KALMAN (Trabaja en variables de desviación) ---
    y_est_norm = C*x_hat;
    innovation = y_meas_norm - y_est_norm;
    x_hat = A*x_hat + B*u_prev + K_kal_calc * innovation;
    
    % --- 5. CONTROLADOR MPC (Trabaja en variables de desviación) ---
    if k==1, dx=zeros(nx,1); else, dx=x_hat-x_old; end
    xa = [dx; y_est_norm]; 
    x_old = x_hat;
    
    R_ref = kron(ones(Np,1), r_model); % Referencia ya ajustada al offset
    f = -PHI_T_Q * (R_ref - F*xa);
    
    U_prev_big = kron(ones(Nc,1), u_prev);
    gamma = [kron(ones(Nc,1), vec_max) - U_prev_big; 
            -kron(ones(Nc,1), vec_min) + U_prev_big];
            
    [delta_u, ~] = solve_qp_hildreth(H, f, M, gamma, H_inv);
    u_new = u_prev + delta_u(1:nu);
    u_prev = u_new;
    
    % --- 6. GUARDAR DATOS (En Absoluto para Graficar) ---
    hist_T_abs_real(1, k) = y_sensor_abs_1; 
    hist_T_abs_real(2, k) = y_sensor_abs_2;
    
    % Estimado Absoluto = Estimado Deviación + Ambiente
    hist_T_abs_est(1, k)  = Model_to_Magnitude(y_est_norm(1)) + T_amb_1;
    hist_T_abs_est(2, k)  = Model_to_Magnitude(y_est_norm(2)) + T_amb_2;
    
    hist_PWM(:, k)    = u_new * Norm_PWM; 
end

%% ========================================================================
%% 6. VISUALIZACIÓN
%% ========================================================================
t_min = (1:Samples)/60;
figure('Name', 'Simulacion MPC con Offset');

% 

% Subplot Temperaturas
ax1 = subplot(3,1,[1 2]);
plot(t_min, hist_T_abs_real(1,:), 'Color', [1 0.6 0.6], 'LineWidth',0.5); hold on; % Rojo claro
plot(t_min, hist_T_abs_real(2,:), 'Color', [0.6 0.6 1], 'LineWidth',0.5);          % Azul claro
plot(t_min, hist_T_abs_est(1,:), 'r', 'LineWidth', 1.5);
plot(t_min, hist_T_abs_est(2,:), 'b', 'LineWidth', 1.5);
plot(t_min, Ref_T1, 'r--', 'LineWidth', 1);
plot(t_min, Ref_T2, 'b--', 'LineWidth', 1);

title(['Control MPC - Temperaturas Absolutas (Offsets: T1=' num2str(T_amb_1) ', T2=' num2str(T_amb_2) ')']);
ylabel('Temperatura [°C]'); 
legend('S1 Real', 'S2 Real', 'T1 Est', 'T2 Est', 'Ref T1', 'Ref T2', 'Location', 'south');
grid on;

% Subplot PWM
ax2 = subplot(3,1,3);
plot(t_min, hist_PWM(1,:), 'r'); hold on;
plot(t_min, hist_PWM(2,:), 'b');
plot(t_min, hist_PWM(3,:), 'g', 'LineWidth', 1.5); 
plot(t_min, hist_PWM(4,:), 'm', 'LineWidth', 1.5); 
title('Esfuerzo de Control');
xlabel('Tiempo [min]'); ylabel('PWM (0-1023)');
legend('BJT1', 'BJT2', 'Fan1', 'Fan2', 'Location', 'south'); grid on; ylim([-50 1100]);
linkaxes([ax1, ax2], 'x');

%% FUNCIONES
function [x, k] = solve_qp_hildreth(H, f, M, gamma, H_inv)
    E = M * H_inv * M';
    P_vec = M * H_inv * f + gamma;
    n_constr = size(M, 1);
    lambda = zeros(n_constr, 1);
    for k = 1:50
        lambda_p = lambda;
        for i = 1:n_constr
            w = E(i,:) * lambda - E(i,i)*lambda(i);
            d = -(P_vec(i) + w) / E(i,i);
            lambda(i) = max(0, d);
        end
        if norm(lambda - lambda_p) < 1e-6, break; end
    end
    x = -H_inv * (f + M' * lambda);
end