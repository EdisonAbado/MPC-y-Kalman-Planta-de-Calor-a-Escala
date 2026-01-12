%% GENERADOR DE CÓDIGO C PARA ESP32 (MPC + KALMAN)
%% DEFINICIÓN DE PARÁMETROS (DEBE COINCIDIR CON TU SIMULACIÓN)
% constantes de Normalización ---
NORM_PWM  = 1023.0; 
NORM_TEMP = 160.0;

A = sys_est.A;
B = sys_est.B;
C = sys_est.C;

% dimensiones
nx = size(A,1); nu = size(B,2); ny = size(C,1);

% sintonizacion Kalman (Recálculo de K) ---
% q_process_val = 0.1; 
% r_sensor_val  = 20;   
Q_KF_MAT = eye(nx) * q_process_val; 
R_KF_MAT = eye(ny) * r_sensor_val;  
[K_kal, ~, ~] = dlqe(A, eye(nx), C, Q_KF_MAT, R_KF_MAT);

% tuning MPC ---
% Np = 90;  % Horizonte Predicción
% Nc = 3;   % Horizonte Control

% weight_error_T1 = 100; 
% weight_error_T2 = 100; 
r_bjt = r_bjt_1; 
% r_fan1 = 5.0; 
% r_fan2 = 5.0;

Q_weight = diag([weight_error_T1, weight_error_T2]);
R_weight = diag([r_bjt, r_bjt, r_fan_1, r_fan_2]);

% restricciones ---
max_pwm_bjt = 0.70; 
max_pwm_fan = 1.00;
vec_min = zeros(nu, 1);
vec_max = [max_pwm_bjt; max_pwm_bjt; max_pwm_fan; max_pwm_fan];

%% CONSTRUCCIÓN DE MATRICES MATEMÁTICAS
% modelo Aumentado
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

% costos H y f (pre-cálculos para optimización)
Q_bar = kron(eye(Np), Q_weight);
R_bar = kron(eye(Nc), R_weight);
H = Phi' * Q_bar * Phi + R_bar; 
H = (H + H')/2; 
PHI_T_Q = Phi' * Q_bar; % Usado para calcular 'f' rápido: f = -PHI_T_Q * (Ref - F*x)

% solver Hildreth (Pre-inversas)
M_block = tril(ones(Nc)); 
M_u = kron(M_block, eye(nu));
M = [M_u; -M_u]; % matriz de restricciones
H_inv = inv(H);
E = M * H_inv * M';      % matriz E principal del algoritmo Hildreth
M_H_INV = M * H_inv;     % usado para calcular vector P: P = M_H_INV * f + gamma

%% ESCRITURA DEL ARCHIVO .h
if ~exist('main', 'dir'), mkdir('main'); end
filename = fullfile('main', 'model_data.h');
fid = fopen(filename, 'w');


fprintf(fid, '/**\n * ARCHIVO GENERADO AUTOMATICAMENTE DESDE MATLAB\n');
fprintf(fid, ' * PROYECTO: Control Termico MIMO (ESP32)\n');
fprintf(fid, ' * FECHA: %s\n */\n\n', datestr(now));

fprintf(fid, '#ifndef MODEL_DATA_H\n');
fprintf(fid, '#define MODEL_DATA_H\n\n');

% definiciones de Dimensiones ---
fprintf(fid, '// --- Dimensiones del Sistema ---\n');
fprintf(fid, '#define NX %d      // Estados Planta\n', nx);
fprintf(fid, '#define NU %d      // Entradas Control\n', nu);
fprintf(fid, '#define NY %d      // Salidas\n', ny);
fprintf(fid, '#define NP %d     // Horizonte Prediccion\n', Np);
fprintf(fid, '#define NC %d      // Horizonte Control\n', Nc);
fprintf(fid, '#define NXA %d     // Estados Aumentados (NX+NY)\n', nxa);
fprintf(fid, '#define N_CONSTR %d // Cantidad Restricciones (2*NC*NU)\n\n', 2*Nc*nu);

% constantes de normalización ---
fprintf(fid, '// --- Factores de Normalizacion ---\n');
fprintf(fid, 'static const float NORM_PWM = %.1f;\n', NORM_PWM);
fprintf(fid, 'static const float NORM_TEMP = %.1f;\n\n', NORM_TEMP);

% función Helper Local ---
writeMat = @(file, name, mat) write_matrix_to_h(file, name, mat);

% escribir Matrices ---
fprintf(fid, '// --- Matrices del Modelo y Kalman ---\n');
writeMat(fid, 'MTX_A', A);
writeMat(fid, 'MTX_B', B);
writeMat(fid, 'MTX_C', C);
writeMat(fid, 'GAIN_K', K_kal);

fprintf(fid, '\n// --- Matrices MPC Pre-Calculadas ---\n');
writeMat(fid, 'MPC_F', F); % predicción Libre
writeMat(fid, 'MPC_PHI_T_Q', PHI_T_Q); % Gradiente Costo

fprintf(fid, '\n// --- Matrices Solver Hildreth ---\n');
writeMat(fid, 'OPT_E', E); % E = M * inv(H) * M'
writeMat(fid, 'OPT_M_H_INV', M_H_INV); % M * inv(H)
writeMat(fid, 'VEC_U_MIN', vec_min);
writeMat(fid, 'VEC_U_MAX', vec_max);

writeMat(fid, 'MPC_H', H);

fprintf(fid, '\n#endif // MODEL_DATA_H\n');
fclose(fid);

fprintf('--> Archivo "%s" generado exitosamente.\n', filename);

%% FUNCIÓN AUXILIAR DE ESCRITURA
function write_matrix_to_h(fid, name, mat)
    [rows, cols] = size(mat);
    % IMPORTANTE transponemos para que al escribir linealmente
    % coincida con el orden Row-Major de C.
    mat_T = mat'; 
    data = mat_T(:);
    
    fprintf(fid, 'static const float %s[%d] = {\n    ', name, rows*cols);
    for k = 1:length(data)
        fprintf(fid, '%12.8f', data(k));
        if k < length(data), fprintf(fid, ', '); end
        if mod(k, cols) == 0 && k < length(data), fprintf(fid, '\n    '); end
    end
    fprintf(fid, '\n};\n');
end
