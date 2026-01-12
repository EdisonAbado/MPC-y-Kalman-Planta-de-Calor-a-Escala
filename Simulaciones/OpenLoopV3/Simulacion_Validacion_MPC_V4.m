%% DEFINICIÓN DE OFFSETS (REALIDAD FÍSICA)
% Definimos la temperatura ambiente (Offset) para cada sensor, cada sensor puede marcar algo distinto al inicio.
T_amb_1 = 21.0; % offset Sensor 1 (Ambiente)
T_amb_2 = 23.0; % offset Sensor 2 

fprintf('Simulación de Desviación.\n');
fprintf('Offset T1: %.1f °C | Offset T2: %.1f °C\n', T_amb_1, T_amb_2);

%% ZONA DE TUNING 
% SINTONIZACION DEL FILTRO DE KALMAN 
% q_process_val = 0.1; 
% r_sensor_val  = 20; 
q_process_val = 0.5; 
r_sensor_val  = 25;   

% SINTONIZACION DEL CONTROLADOR MPC 
Np = 90;  
Nc = 3;   

% COSTOS DE ERROR (Q)
weight_error_T1 = 100; 
weight_error_T2 = 100; 

% COSTOS DE ACTUADORES (R)
r_bjt_1  = 10;   
r_bjt_2  = 10;   
r_fan_1  = 30;
r_fan_2  = 30; 

% RESTRICCIONES DE SEGURIDAD (0.0 a 1.0) ---
max_pwm_bjt = 0.70; 
max_pwm_fan = 1.00; 

%% 3. DEFINICIÓN DEL SISTEMA Y CONVERSIÓN
Norm_PWM  = 1023.0; 
Norm_Temp = 160.0; 

% Funciones de Conversión 
% funciones son solo para escalar magnitudes, 
% NO manejan el offset. El offset se maneja explícitamente en el bucle
Magnitude_to_Model = @(delta_T) delta_T / Norm_Temp;
Model_to_Magnitude = @(y_norm)  y_norm * Norm_Temp;

% energía interna acumulada en el sistema. No son necesariamente temperaturas 
% directas, sino una mezcla matemática que describe la inercia térmica
A = sys_est.A;

% entradas: [PWM_BJT1, PWM_BJT2, PWM_Fan1, PWM_Fan2]
B = sys_est.B;

% salidas: [Temp1, Temp2]
C = sys_est.C;

% Matriz D (la temperatura no cambia instantáneamente en el tiempo t=0 - 
% nula en sistemas térmicos típicos)
D = sys_est.D;

% Matriz K (Ganancia de perturbación estimada por N4SID)
% Útil si vas a usar el observador por defecto, aunque para MPC
% solemos recalcular el filtro de Kalman (dlqe) usando Q y R de ruido.
K = sys_est.K;

% Dimensiones del sistema
nx = size(A,1); % Número de estados (3)
nu = size(B,2); % Número de entradas (4)
ny = size(C,1); % Número de salidas (2)
Ts = 1;         % Tiempo de muestreo


%% CÁLCULO KALMAN Y MPC (SETUP)
% Kalman DLQE
Q_KF_MAT = eye(nx) * q_process_val; 
R_KF_MAT = eye(ny) * r_sensor_val;  
[K_kal_calc, P_inf, ~] = dlqe(A, eye(nx), C, Q_KF_MAT, R_KF_MAT);

% matrices MPC
Q_weight = diag([weight_error_T1, weight_error_T2]);
R_weight = diag([r_bjt_1, r_bjt_2, r_fan_1, r_fan_2]);

% modelo Aumentado
Aa = [A, zeros(nx, ny); C*A, eye(ny)];
Ba = [B; C*B];
Ca = [zeros(ny, nx), eye(ny)];
nxa = size(Aa,1);

% predicción (F y Phi)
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

% costos H y f
Q_bar = kron(eye(Np), Q_weight);
R_bar = kron(eye(Nc), R_weight);
H = Phi' * Q_bar * Phi + R_bar; % matriz Hessiana
H = (H + H')/2; % asegura simetría numérica perfecta
PHI_T_Q = Phi' * Q_bar;
H_inv = inv(H);

% restricciones
vec_min = zeros(nu, 1);
vec_max = [max_pwm_bjt; max_pwm_bjt; max_pwm_fan; max_pwm_fan];
M_block = tril(ones(Nc)); 
M_u = kron(M_block, eye(nu));
M = [M_u; -M_u]; 

%% SIMULACIÓN
Samples = 20 * 60; 

% --- Perfil de Referencia ABSOLUTO (°C) ---
% Ref_T1 = 20 * ones(1, Samples); 
% Ref_T2 = 20 * ones(1, Samples);
% Ref_T1(1 : 300) = 20;         Ref_T2(1 : 300) = 20;       
% Ref_T1(301 : 1500) = 30;      Ref_T2(301 : 1500) = 30;  
% Ref_T1(1501 : 2700) = 45;     Ref_T2(1501 : 2700) = 45; 
% Ref_T1(2701 : 3900) = 60;     Ref_T2(2701 : 3900) = 60;   
% Ref_T1(3901 : 5100) = 50;     Ref_T2(3901 : 5100) = 50;   
% Ref_T1(5101 : 6300) = 60;     Ref_T2(5101 : 6300) = 60;   
% Ref_T1(6301 : 7500) = 80;     Ref_T2(6301 : 7500) = 30;   
% Ref_T1(7501 : 8400) = 40;     Ref_T2(7501 : 8400) = 40;   
% Ref_T1(8401 : 9600) = 25;     Ref_T2(8401 : 9600) = 80;   
% Ref_T1(9601 : 10200) = 40;    Ref_T2(9601 : 10200) = 40;  
% Ref_T1(10201 : 10500) = 45;   Ref_T2(10201 : 10500) = 35; 
% Ref_T1(10501 : end) = 25;     Ref_T2(10501 : end) = 25;   

Ref_T1 = 10 * ones(1, Samples); 
Ref_T2 = 10 * ones(1, Samples);
Ref_T1(1 : 180) = T_amb_1;      Ref_T2(1 : 180) = T_amb_2;       
Ref_T1(181 : 360) = 45;         Ref_T2(181 : 360) = 45;  
Ref_T1(361 : 540) = 60;         Ref_T2(361 : 540) = 30; 
Ref_T1(541 : 780) = 45;         Ref_T2(541 : 780) = 45;   
Ref_T1(781 : 1020) = 30;        Ref_T2(781 : 1020) = 60;   
Ref_T1(1021 : end) = T_amb_1;   Ref_T2(1021 : end) = T_amb_2;   



% inicialización variables
x_real = zeros(nx,1);   
x_hat  = zeros(nx,1);   
u_prev = zeros(nu,1);   
x_old  = zeros(nx,1); % necesario inicializar

hist_T_abs_real = zeros(ny, Samples); % historial Absoluto (°C)
hist_T_abs_est  = zeros(ny, Samples); % historial Estimado Absoluto
hist_PWM        = zeros(nu, Samples);

for k = 1:Samples
    % PROCESAMIENTO DE REFERENCIA (Usuario -> Controlador)
    % El usuario pide temperatura Absoluta, pero el modelo trabaja en Desviación.
    % restamos el offset ambiental a la referencia.
    
    r_abs_target = [Ref_T1(k); Ref_T2(k)];
    
    r_delta_C_1 = r_abs_target(1) - T_amb_1; % Desviación deseada T1
    r_delta_C_2 = r_abs_target(2) - T_amb_2; % Desviación deseada T2
    
    % Normalizamos la desviación
    r_model = [Magnitude_to_Model(r_delta_C_1); 
               Magnitude_to_Model(r_delta_C_2)];
    
    % PLANTA REAL (Generación de Datos Físicos))
    w_noise = randn(nx, 1) * 0.0005; 
    x_real = A*x_real + B*u_prev + w_noise;
    
    % La salida 'y_dev_real' es el incremento sobre el ambiente (Delta T)
    v_noise = randn(ny, 1) * (0.5 / Norm_Temp); 
    y_dev_real = C*x_real + v_noise; 
    
    % SIMULACIÓN DEL SENSOR El LM35 lee Temperatura Absoluta
    % T_sensor = Delta_T + T_ambiente
    y_sensor_abs_1 = Model_to_Magnitude(y_dev_real(1)) + T_amb_1;
    y_sensor_abs_2 = Model_to_Magnitude(y_dev_real(2)) + T_amb_2;
    
    % MICROCONTROLADOR Procesamiento de Lectura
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


%% VISUALIZACIÓN

t_min = (1:Samples)/60;
figure('Name', 'Simulacion MPC con Offset');

% subplot Temperaturas
subplot(3,1,[1 2]);
plot(t_min, hist_T_abs_real(1,:), 'Color', [1 0.6 0.6], 'LineWidth',0.5); hold on; % rjo claro
plot(t_min, hist_T_abs_real(2,:), 'Color', [0.6 0.6 1], 'LineWidth',0.5); % azul claro
plot(t_min, hist_T_abs_est(1,:), 'r', 'LineWidth', 1.5);
plot(t_min, hist_T_abs_est(2,:), 'b', 'LineWidth', 1.5);
plot(t_min, Ref_T1, 'r--', 'LineWidth', 1);
plot(t_min, Ref_T2, 'b--', 'LineWidth', 1);

title(['Control MPC - Temperaturas Absolutas (Offsets: T1=' num2str(T_amb_1) ', T2=' num2str(T_amb_2) ')']);
ylabel('Temperatura [°C]'); 
legend('S1 Real', 'S2 Real', 'T1 Est', 'T2 Est', 'Ref T1', 'Ref T2', 'Location', 'south');
grid on;

% subplot PWM
subplot(3,1,3);
plot(t_min, hist_PWM(1,:), 'r'); hold on;
plot(t_min, hist_PWM(2,:), 'b');
plot(t_min, hist_PWM(3,:), 'g', 'LineWidth', 1.5); 
plot(t_min, hist_PWM(4,:), 'm', 'LineWidth', 1.5); 
title('Esfuerzo de Control');
xlabel('Tiempo [min]'); ylabel('PWM (0-1023)');
legend('BJT1', 'BJT2', 'Fan1', 'Fan2', 'Location', 'south'); grid on; ylim([-50 1100]);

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