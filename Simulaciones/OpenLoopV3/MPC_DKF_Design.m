clear; clc; close all;

% Modelo y parámetros obtenidos desde matlab n4sid
A = [0.9956, 0.0007263, 0.008664; 
     0.003747, 0.9933, 0.004758; 
     -0.003004, 0.003595, 0.9775];

B = [-0.0002412, -0.001931, 0.0001852, 0.00028; 
     -0.002199, 0.001173, -0.0009244, 0.001173; 
      0.00243, 0.001691, 0.006182, -0.007118];

C = [-4.458, -4.313, -0.03081; 
     -6.513, -1.485, -0.05604];

nx = 3; % número de estados internos 
nu = 4; % entradas de control
ny = 2; % número de salidas medidas

% Parámetros del MPC
Np = 60; % horizonte de predicción
Nc = 3; % Horizonte de control solo se calcula libremente esa cantidad de 
% pasos(mantener bajo para el ESP). Con $N_c=3$ y 4 entradas, la matriz 
% Hessiana es de 12 x 12, si se usara N_c=30, sería de 120 x 120,
% complicado para el micro, igual, probar habrá que probar rendimiento
Ts = 1; % cada segundo :)

% Definimos el costo individual de cada actuador
r_bjt1 = 0.1;  % Barato (queremos que caliente fácil)
r_bjt2 = 0.1;  % Barato
r_fan1 = 50;  % CARO (Penalización media para el ventilador 1)
r_fan2 = 1000;  % MUY CARO (Penalización alta para el ventilador 2)

% Los pesos
Q_weight = [20 0; 0 20]; % Peso en error de salida (Mantener alto para prioridad en tracking)
R_weight = diag([r_bjt1, r_bjt2, r_fan1, r_fan2]); % Peso en cambio de control * matriz I(4x4)

% Configuración del Filtro de Kalman (Simulación)
Q_kf = eye(nx) * 0.1; % representa la incertidumbre del proceso real. ¿Hay corrientes de aire 
% que no modelaste? ¿El voltaje de la fuente fluctúa? ¿Las matrices A y B tienen errores?
R_kf = eye(ny) * 0.5; % representa la varianza del ruido de tus sensores LM35 + el ADC del ESP32.

%CONSTRUCCIÓN DE MATRICES MPC (una sola vez)

% Modelo aumentado (para una acción integral)
% xa = [dx; y]
Aa = [A, zeros(nx, ny); C*A, eye(ny)];
Ba = [B; C*B];
Ca = [zeros(ny, nx), eye(ny)];
nxa = size(Aa,1);
% al controlar el incremento, introducimos un Integrador natural. 
% Esto garantiza que el error en estado estacionario sea CERO, 
% incluso si el modelo no es perfecto como se vió en el modelado.

% Construcción de matrices de predicción F y Phi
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
    if i < Np
        v = Ca * Aa^(i) * Ba;
    end
end

% Construcción de Hessian (H) y matrices de costo
% Q_bar y R_bar son diagonales por bloques
Q_bar = kron(eye(Np), Q_weight);
R_bar = kron(eye(Nc), R_weight);

H = Phi' * Q_bar * Phi + R_bar; % Matriz Hessiana (Constante)
H = (H + H')/2; % Asegurar simetría perfecta numérica
H_inv = inv(H); % Pre-calculamos la inversa para simplificar cálculos sin restricciones

%% 3. RESTRICCIONES (Constraints)
% Queremos: u_min <= u(k-1) + sum(du) <= u_max
% u_min = 0, u_max_BJT = 0.5, u_max_FAN = 1.0

% Definimos u_min y u_max para las 4 entradas
vec_min = [0; 0; 0; 0];
vec_max = [0.5; 0.5; 1.0; 1.0]; % <--- AQUI ESTAN TUS LIMITES REALES

% Matrices para Hildreth: M * dU <= gamma
% M es una matriz triangular inferior por bloques (suma acumulativa de dU)
M_block = tril(ones(Nc)); 
M_u = kron(M_block, eye(nu));
M = [M_u; -M_u]; % Restricciones Max y Min concatenadas

% --- OPTIMIZACIÓN HILDRETH PARTE 2 ---
% Matriz E = M * H_inv * M' (Denso, usado en el bucle Hildreth)
E = (M/H) * M'; % M por la inversa de H por M transpuesta ------------<<

% Matriz auxiliar para vector P: K_aux = M * H_inv
% P_vec = K_aux * f + gamma
M_H_inv = M /H; % M por inversa de H ------------------<<, no usé H_in por recomendacion de matlab, por inexactitud decía


%% 4. SIMULACIÓN DE VERIFICACIÓN
fprintf('Simulando control para verificar lógica...\n');
Samples = 800;
r_signal = [0.55; 0.45]; 
x_real = [0;0;0]; x_hat = [0;0;0];
u_prev = zeros(nu,1); 
P_cov = eye(nx);
hist_y = []; hist_u = [];

% Pre-computo para simulación (f)
Phi_T_Q = Phi' * Q_bar; % Auxiliar para calcular f rápido

for k = 1:Samples
    % Planta
    y_meas = C*x_real; 
    x_real = A*x_real + B*u_prev; 
    
    % Kalman (Simulado)
    x_pred = A*x_hat + B*u_prev;
    P_pred = A*P_cov*A' + Q_kf;
    S = C*P_pred*C' + R_kf;
    K_kal = P_pred*C'/S;
    x_hat = x_pred + K_kal*(y_meas - C*x_pred);
    P_cov = (eye(nx) - K_kal*C)*P_pred;
    
    % MPC Preparación
    if k==1, dx=x_hat; else, dx=x_hat-x_old; end
    xa = [dx; y_meas];
    x_old = x_hat;
    
    % Calculo de f y gamma
    R_ref = kron(ones(Np,1), r_signal);
    f = -Phi_T_Q * (R_ref - F*xa);
    
    U_prev_big = kron(ones(Nc,1), u_prev);
    gamma = [kron(ones(Nc,1), vec_max) - U_prev_big; 
            -kron(ones(Nc,1), vec_min) + U_prev_big];
            
    % Solver Hildreth
    [delta_u, ~] = solve_qp_hildreth(H, f, M, gamma);
    
    % Aplicar
    u_new = u_prev + delta_u(1:nu);
    u_prev = u_new;
    hist_y = [hist_y y_meas]; hist_u = [hist_u u_new];
end

%% GRAFICAS
t = 1:Samples;
figure(1);
subplot(2,1,1); 
plot(t, hist_y(1,:), 'r', 'LineWidth', 2); hold on;
plot(t, hist_y(2,:), 'b', 'LineWidth', 2);
yline(0.55, '--r'); yline(0.45, '--b');
grid on; legend('Temp 1', 'Temp 2');
title('Control MPC con Restricciones Estrictas');
xlabel('Tiempo (s)');
ylabel('Temperatura normalizada');

subplot(2,1,2);
plot(t, hist_u(1,:), 'r'); hold on;
plot(t, hist_u(2,:), 'b');
plot(t, hist_u(3,:), 'g--');
plot(t, hist_u(4,:), 'm--');
yline(0.5, 'k', 'LIMITE BJT');
grid on; legend('BJT1', 'BJT2', 'Fan1', 'Fan2');
title('Salidas de Control (Observe saturación exacta en 0.5)');
xlabel('Tiempo (s)');
ylabel('PWM de 10 bits Normalizado');


%% 5. GENERACIÓN DE CÓDIGO C (model_data.h)

% Crear carpeta 'main' si no existe
if ~exist('main', 'dir')
    mkdir('main');
end
filename = fullfile('main', 'model_data.h');
fid = fopen(filename, 'w');

fprintf(fid, '// ARCHIVO GENERADO AUTOMATICAMENTE DESDE MATLAB\n');
fprintf(fid, '// FECHA: %s\n\n', datestr(now));
fprintf(fid, '#ifndef MODEL_DATA_H\n');
fprintf(fid, '#define MODEL_DATA_H\n\n');

fprintf(fid, '// Dimensiones\n');
fprintf(fid, '#define NX %d\n#define NU %d\n#define NY %d\n', nx, nu, ny);
fprintf(fid, '#define NP %d\n#define NC %d\n#define NXA %d\n', Np, Nc, nxa);
fprintf(fid, '#define N_CONSTR %d // Numero de restricciones (2*NC*NU)\n\n', 2*Nc*nu);

writeMat = @(file, name, mat) write_matrix_to_h(file, name, mat);

fprintf(fid, '// --- Modelo ---\n');
writeMat(fid, 'A', A);
writeMat(fid, 'B', B);
writeMat(fid, 'C', C);

fprintf(fid, '\n// --- Kalman ---\n');
writeMat(fid, 'Q_KF', Q_kf);
writeMat(fid, 'R_KF', R_kf);
writeMat(fid, 'P_INIT', eye(nx));

fprintf(fid, '\n// --- MPC Matrices Básicas ---\n');
writeMat(fid, 'F', F);
% Exportamos Phi' * Q_bar para calcular 'f' rápido en C
% f = - PHI_T_Q * (Ref - F*xa)
writeMat(fid, 'PHI_T_Q', Phi' * Q_bar); 
writeMat(fid, 'H', H);

fprintf(fid, '\n// --- Hildreth Optimizacion (Pre-calculados) ---\n');
% E = M * H_inv * M'
writeMat(fid, 'E', E);
% M_H_INV = M * H_inv (para calcular vector P del dual)
writeMat(fid, 'M_H_INV', M_H_inv); 
% Exportamos M y Limites para calcular gamma
writeMat(fid, 'M', M); % Aunque M ya está implícito en E, se usa para check
writeMat(fid, 'U_MIN', vec_min);
writeMat(fid, 'U_MAX', vec_max);

fprintf(fid, '\n#endif // MODEL_DATA_H\n');
fclose(fid);
fprintf('--> Archivo GENERADO: %s\n', filename);


%% FUNCIONES AUXILIARES (Al final del archivo)
function write_matrix_to_h(fid, name, mat)
    [rows, cols] = size(mat);
    mat_T = mat'; % Transponer para Row-Major
    data = mat_T(:);
    fprintf(fid, 'static const float %s[%d] = {\n    ', name, rows*cols);
    for k = 1:length(data)
        fprintf(fid, '%12.8f', data(k));
        if k < length(data), fprintf(fid, ', '); end
        if mod(k, cols) == 0, fprintf(fid, '\n    '); end
    end
    fprintf(fid, '};\n');
end

function [x, k] = solve_qp_hildreth(H, f, M, gamma)
    H_inv = inv(H);
    E = M * H_inv * M';
    P_vec = M * H_inv * f + gamma;
    [n_constr, ~] = size(M);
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