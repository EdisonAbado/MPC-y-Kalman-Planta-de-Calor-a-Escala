clc
clear
% 1. Definir el nombre del archivo
archivo1 = 'teleplot_2026-1-4_7-1-Data.csv';
% archivo1 = 'teleplot_2026-1-2_10-3_Beta2.csv';


% 2. Leer el archivo CSV
% 'Delimiter', ';' especifica que los datos se separan por punto y coma.
% NOTA: Si tus decimales usan coma (ej: 45,6) en lugar de punto (45.6),
% descomenta la parte de 'DecimalSeparator'.
data1 = readmatrix(archivo1, 'Delimiter', ';'); %, 'DecimalSeparator', ',');

% Si readmatrix falla (versiones viejas de MATLAB), usa csvread o dlmread:
% data = dlmread(archivo, ';', 1, 0); % El '1' salta la cabecera si existe

% 3. Extraer las columnas crudas (incluyen los NaNs/vacíos)
% La columna 1 se ignora (tiempo)

% Temp1_raw_v1 = data1(1:75105, 7); % Columna 3
% Temp2_raw_v1 = data1(1:75105, 8); % Columna 3
% PWM_fan1_raw_v1 = data1(1:75105, 5);
% PWM_fan2_raw_v1 = data1(1:75105, 6);
% PWM_Tip1_raw_v1 = data1(1:75105, 3);
% PWM_Tip2_raw_v1 = data1(1:75105, 4);

Temp1_raw_v1 = data1(1:end, 7); % Columna 3
Temp2_raw_v1 = data1(1:end, 8); % Columna 3
PWM_fan1_raw_v1 = data1(1:end, 5);
PWM_fan2_raw_v1 = data1(1:end, 6);
PWM_Tip1_raw_v1 = data1(1:end, 3);
PWM_Tip2_raw_v1 = data1(1:end, 4);



% 4. Limpiar los arreglos unidimensionales
% Usamos la función 'isnan' para encontrar qué filas NO son vacías (~)
% y nos quedamos solo con los datos reales.

% 1. Definir factores de escala
SCALE_PWM = 1023;
SCALE_TEMP = 160;

sensor1_raw = Temp1_raw_v1(~isnan(Temp1_raw_v1));
sensor2_raw = Temp2_raw_v1(~isnan(Temp2_raw_v1));
pwm_fan1_raw = PWM_fan1_raw_v1(~isnan(PWM_fan1_raw_v1));
pwm_fan2_raw = PWM_fan2_raw_v1(~isnan(PWM_fan2_raw_v1));
pwm_tip1_raw = PWM_Tip1_raw_v1(~isnan(PWM_Tip1_raw_v1));
pwm_tip2_raw = PWM_Tip2_raw_v1(~isnan(PWM_Tip2_raw_v1));




% Raw a grados C
sensor1_c = (-0.147812)*sensor1_raw + 236.1915;
sensor2_c = (-0.147812)*sensor2_raw + 270.9991;


sensor1_v1 = sensor1_c/SCALE_TEMP;
sensor2_v1 = sensor2_c/SCALE_TEMP;

% sensor1_v1 = sensor1_raw/SCALE_TEMP;
% sensor2_v1 = sensor2_raw/SCALE_TEMP;

PWM_fan1_v1 = pwm_fan1_raw/SCALE_PWM;
PWM_fan2_v1 = pwm_fan2_raw/SCALE_PWM;

PWM_Tip1_v1 = pwm_tip1_raw/SCALE_PWM;
PWM_Tip2_v1 = pwm_tip2_raw/SCALE_PWM;


% --- Verificación ---
fprintf('Proceso completado.\n');
fprintf('Datos leídos en un minuto: %d\n', length(sensor1_v1));

NumDatos1 = length(sensor2_v1); %para el caso de transformación de tabla a 
% datos, se usa las llaves {...} en vez de paréntesis
T_s = 1;

tiempo_final= (NumDatos1-1) * T_s; 

Tiempo1 = linspace(0, tiempo_final, NumDatos1)'; %Se usa la comilla simple ' para la transpuesta del arreglo


U_total = [PWM_Tip1_v1, PWM_Tip2_v1, PWM_fan1_v1, PWM_fan2_v1];
Y_total = [sensor1_v1, sensor2_v1];

T_amb_1 = mean(Y_total(1:120, 1)) 
T_amb_2 = mean(Y_total(1:120, 2))

% Restar el offset (Crear variables Delta)
Y_ident = Y_total;
Y_ident(:, 1) = Y_total(:, 1) - T_amb_1;
Y_ident(:, 2) = Y_total(:, 2) - T_amb_2;

datos = iddata(Y_ident, U_total, T_s);

% datos = iddata(Y_total, U_total, T_s);



datos.InputName  = {'PWM de BJT 1', 'PWM de BJT 2', 'PWM de ventilador 1', 'PWM de ventilador 2'}; % Tus nombres reales
datos.OutputName = {'Temperatura de LM35 1', 'Temperatura de LM35 2'}; % Tus nombres reales
datos.TimeUnit   = 'seconds';

datos_matriz = [U_total, Y_total];

U_ident = U_total;

% Guardamos
writematrix(datos_matriz, 'datos_simulacion_raw.csv');

% Simular la respuesta del modelo


% Graficar
% Crear objeto iddata para validación
% iddata(SalidasReales, Entradas, Ts)
% datos_validacion = iddata([y1_real, y2_real], U_val, 1);


% 1. Cargar tus datos en un objeto iddata (si no lo tienes ya)
% Importante: Ts debe ser el mismo (1 segundo)


% 2. LA CLAVE: Usar 'compare' forzando SIMULACIÓN (no predicción)
% Esto ignora la matriz K y evalúa si las matrices A y B son buenas por sí solas.

% Asumiendo que 'datos' es tu objeto iddata original con Ts=1s
% Vamos a remuestrear a Ts = 5 segundos o 10 segundos
% El '1, 10' significa: "toma 1 de cada 10 muestras" (y aplica filtro anti-aliasing)

% Comparar y obtener porcentaje de fit

% Crear una nueva figura con fondo blanco (mejor para reportes)
figure(1);

% --- SUBPLOT 1: SALIDAS (Sensores de Temperatura) ---
subplot(3,1,1); % 3 filas, 1 columna, posición 1
plot(Tiempo1, sensor1_v1, 'LineWidth', 1, 'DisplayName', 'Sensor 1 (V1)');
hold on;
plot(Tiempo1, sensor2_v1, '-.',  'LineWidth', 1, 'DisplayName', 'Sensor 2 (V1)');
hold off;

title('Respuesta del Sistema: Temperatura');
ylabel('Sensor LM35 normalizado');
legend('show', 'Location', 'southeast');
grid on; grid minor;
% Ajustar límites si es necesario (opcional)
% ylim([20 60]); 

% --- SUBPLOT 2: ENTRADAS ACTUADORES (Calentadores/TIPs) ---
subplot(3,1,2); % Posición 2
stairs(Tiempo1, PWM_Tip1_v1, 'LineWidth', 1, 'DisplayName', 'PWM Tip 1');
hold on;
stairs(Tiempo1, PWM_Tip2_v1, '-.', 'LineWidth', 1, 'DisplayName', 'PWM Tip 2');
hold off;

title('Señales de Control: Calentadores (TIP31C)');
ylabel('PWM normalizado');
legend('show', 'Location', 'northeast');
grid on; grid minor;

% --- SUBPLOT 3: ENTRADAS ACTUADORES (Ventiladores) ---
subplot(3,1,3); % Posición 3
stairs(Tiempo1, PWM_fan1_v1, 'LineWidth', 1, 'DisplayName', 'PWM Fan 1');
hold on;
stairs(Tiempo1, PWM_fan2_v1, '-.', 'LineWidth', 1, 'DisplayName', 'PWM Fan 2');
hold off;

title('Señales de Control: Ventiladores');
xlabel('Tiempo [s]');
ylabel('PWM normalizado');
legend('show', 'Location', 'southeast');
grid on; grid minor;

% --- SINCRONIZACIÓN ---
% Esto permite que al hacer zoom en el eje de tiempo en una gráfica,
% las otras dos se muevan automáticamente al mismo punto.




%figure(2);
%compare(datos, ss2_simulation68);


% 1. Configuración de las opciones del algoritmo N4SID
opt = n4sidOptions('Focus', 'simulation'); % Enfoque en simulación (pedido)
opt.N4Horizon = [60 30 30];                % Horizonte [r sy su] (pedido)
opt.N4Weight = 'all';                      % Algoritmo de peso (Canonical Variate Analysis)

% --- Parámetros adicionales recomendados ---
opt.EnforceStability = true;  % Forzar estabilidad (Crucial para sistemas térmicos)
opt.Display = 'on';           % Ver el progreso en la consola

% 2. Ejecución de la estimación (Modelo de orden 4)
sys_est = n4sid(datos, 3, opt);

% 3. Validación rápida (Comparar modelo vs datos reales)
figure(2);
compare(datos, sys_est);
grid on
grid minor



% Esto genera solo la gráfica de valores singulares para que elijas 'n' visualmente
% y devuelve el modelo con el orden que seleccionaste con el mouse.
% sys_mimo = n4sid(data, 'best');



%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%5

% --- 1. Definición de Rangos y PWMs ---
% Columna 1: PWM | Columna 2: Inicio Índice | Columna 3: Fin Índice
% Nota: MATLAB inicia en índice 1. Si tu dato "0" es el primero, usamos 1.
configuracion = [
      0,    1,  200;
    110, 1200, 1400;
    150, 2300, 2500;
    300, 3500, 3700;
    450, 4800, 5000;
    600, 6000, 6200
];

% Extraer vectores para facilitar lectura
pwms_val = configuracion(:, 1);
idx_ini  = configuracion(:, 2);
idx_fin  = configuracion(:, 3);

% --- 2. Cálculo de Promedios ---
n_zonas = length(pwms_val);
prom_sensor1 = zeros(n_zonas, 1);
prom_sensor2 = zeros(n_zonas, 1);

for k = 1:n_zonas
    % Definir el rango de índices actual
    rango = idx_ini(k) : idx_fin(k);
    
    % Calcular la media (mean) para ese rango en ambos sensores
    prom_sensor1(k) = mean(sensor1_raw(rango));
    prom_sensor2(k) = mean(sensor2_raw(rango));
end



% --- 3. Mostrar Resultados en Tabla ---
Resultados = table(pwms_val, idx_ini, idx_fin, prom_sensor1, prom_sensor2, ...
    'VariableNames', {'PWM_Input', 'Inicio_Idx', 'Fin_Idx', 'Promedio_S1', 'Promedio_S2'});

disp('--- Tabla de Asociación: PWM vs Valor Promedio de Sensores ---');
disp(Resultados);

% --- 4. (Opcional) Visualización de Verificación ---
% Esto grafica los datos y pone cuadros rojos sobre las zonas que promediaste
% para verificar que no agarraste zonas de subida/bajada por error.
figure('Name', 'Verificacion de Zonas de Promedio');
plot(sensor1_raw, 'Color', [0.7 0.7 0.7], 'DisplayName', 'Datos Crudos S1'); hold on;
plot(sensor2_raw, 'Color', [0.8 0.8 0.8], 'DisplayName', 'Datos Crudos S2');

for k = 1:n_zonas
    x_patch = [idx_ini(k), idx_fin(k), idx_fin(k), idx_ini(k)];
    y_limits = ylim;
    y_patch = [y_limits(1), y_limits(1), y_limits(2), y_limits(2)];
    
    % Dibujar área sombreada
    patch(x_patch, y_patch, 'g', 'FaceAlpha', 0.2, 'EdgeColor', 'none', ...
        'DisplayName', ['Zona PWM ' num2str(pwms_val(k))]);
    
    % Marcar el promedio calculado
    plot([idx_ini(k) idx_fin(k)], [prom_sensor1(k) prom_sensor1(k)], 'r-', 'LineWidth', 2, 'HandleVisibility','off');
    plot([idx_ini(k) idx_fin(k)], [prom_sensor2(k) prom_sensor2(k)], 'b-', 'LineWidth', 2, 'HandleVisibility','off');
end
title('Verificación Visual de las Zonas de Promedio');
ylabel('Amplitud Sensor'); xlabel('Muestras');
grid on;

figure(4)
% para comparar ploteos
plot(pwm_fan1_raw, '-.',  'LineWidth', 6)
hold on
plot(pwm_fan2_raw, '--',  'LineWidth', 6)
hold on
plot(pwm_tip1_raw, 'LineWidth', 4)
hold on
plot(pwm_tip2_raw, 'LineWidth', 2)
hold on
plot(sensor1_raw)
hold on
plot(sensor2_raw)
hold on 
grid minor