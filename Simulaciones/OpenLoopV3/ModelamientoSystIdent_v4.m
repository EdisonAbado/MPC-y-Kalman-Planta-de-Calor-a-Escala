clc
clear
% definir el nombre del archivo
archivo1 = 'teleplot_2026-1-4_7-1-Data.csv';
% archivo1 = 'teleplot_2026-1-2_10-3_Beta2.csv';


% leer el archivo CSV
% 'Delimiter', ';' especifica que los datos se separan por punto y coma.
data1 = readmatrix(archivo1, 'Delimiter', ';'); 

% extraer las columnas crudas (incluyen los NaNs/vacíos)

% Temp1_raw_v1 = data1(1:40108, 7); % Columna 3
% Temp2_raw_v1 = data1(1:40108, 8); % Columna 3
% PWM_fan1_raw_v1 = data1(1:40105, 5);
% PWM_fan2_raw_v1 = data1(1:40106, 6);
% PWM_Tip1_raw_v1 = data1(1:40105, 3);
% PWM_Tip2_raw_v1 = data1(1:40105, 4);

Temp1_raw_v1 = data1(1:end, 7); % columna 7
Temp2_raw_v1 = data1(1:end, 8); % columna 8
PWM_fan1_raw_v1 = data1(1:end, 5);
PWM_fan2_raw_v1 = data1(1:end, 6);
PWM_Tip1_raw_v1 = data1(1:end, 3);
PWM_Tip2_raw_v1 = data1(1:end, 4);


% limpiar los arreglos unidimensionales
% definir factores de escala
SCALE_PWM = 1023;
SCALE_TEMP = 160;

sensor1_raw = Temp1_raw_v1(~isnan(Temp1_raw_v1));
sensor2_raw = Temp2_raw_v1(~isnan(Temp2_raw_v1));
pwm_fan1_raw = PWM_fan1_raw_v1(~isnan(PWM_fan1_raw_v1));
pwm_fan2_raw = PWM_fan2_raw_v1(~isnan(PWM_fan2_raw_v1));
pwm_tip1_raw = PWM_Tip1_raw_v1(~isnan(PWM_Tip1_raw_v1));
pwm_tip2_raw = PWM_Tip2_raw_v1(~isnan(PWM_Tip2_raw_v1));

% raw a grados C
sensor1_c = (-0.147812)*sensor1_raw + 236.1915;
sensor2_c = (-0.147812)*sensor2_raw + 270.9991;

sensor1_v1 = sensor1_c/SCALE_TEMP;
sensor2_v1 = sensor2_c/SCALE_TEMP;

PWM_fan1_v1 = pwm_fan1_raw/SCALE_PWM;
PWM_fan2_v1 = pwm_fan2_raw/SCALE_PWM;

PWM_Tip1_v1 = pwm_tip1_raw/SCALE_PWM;
PWM_Tip2_v1 = pwm_tip2_raw/SCALE_PWM;

% verificación ---
% length(sensor1_v1);

NumDatos1 = length(sensor2_v1); %para el caso de transformación de tabla a 
% datos, se usa las llaves {...} en vez de paréntesis
T_s = 1;

tiempo_final= (NumDatos1-1) * T_s; 

Tiempo1 = linspace(0, tiempo_final, NumDatos1)'; %la comilla simple ' para la transpuesta del arreglo

U_total = [PWM_Tip1_v1, PWM_Tip2_v1, PWM_fan1_v1, PWM_fan2_v1];
Y_total = [sensor1_v1, sensor2_v1];

T_amb_1 = mean(Y_total(14200:end, 1))
T_amb_2 = mean(Y_total(14200:end, 2))

% restar el offset (crear variables delta)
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

% guardamos
writematrix(datos_matriz, 'datos_simulacion_raw.csv');


% Comparar y obtener porcentaje de fit
figure(1);

% sensores de Temperatura 
subplot(3,1,1); 
plot(Tiempo1, sensor1_v1, 'LineWidth', 1, 'DisplayName', 'Sensor 1 (V1)');
hold on;
plot(Tiempo1, sensor2_v1, '-.',  'LineWidth', 1, 'DisplayName', 'Sensor 2 (V1)');
title('Respuesta del Sistema: Temperatura');
ylabel('Sensor LM35 normalizado');
legend('show', 'Location', 'southeast');
grid on; 
grid minor;
% ylim([20 60]); 

% calentadores/TIPs
subplot(3,1,2); 
stairs(Tiempo1, PWM_Tip1_v1, 'LineWidth', 1, 'DisplayName', 'PWM Tip 1');
hold on;
stairs(Tiempo1, PWM_Tip2_v1, '-.', 'LineWidth', 1, 'DisplayName', 'PWM Tip 2');
title('Señales de Control: Calentadores (TIP31C)');
ylabel('PWM normalizado');
legend('show', 'Location', 'northeast');
grid on; 
grid minor;

% ventiladores
subplot(3,1,3); 
stairs(Tiempo1, PWM_fan1_v1, 'LineWidth', 1, 'DisplayName', 'PWM Fan 1');
hold on;
stairs(Tiempo1, PWM_fan2_v1, '-.', 'LineWidth', 1, 'DisplayName', 'PWM Fan 2');
title('Señales de Control: Ventiladores');
xlabel('Tiempo [s]');
ylabel('PWM normalizado');
legend('show', 'Location', 'southeast');
grid on; 
grid minor;


% configuración de las opciones del algoritmo N4SID
opt = n4sidOptions('Focus', 'simulation'); % Enfoque en simulación 
opt.N4Horizon = [90 30 30]; % Horizonte [r sy su] 
opt.N4Weight = 'all';  % Algoritmo de peso (Canonical Variate Analysis), MOESP, SSARX

% parámetros adicionales recomendados --
opt.EnforceStability = true;  % forzar estabilidad (Crucial para sistemas térmicos)
opt.Display = 'on'; % ver el progreso en la consola

% ejecución de la estimación (modelo de orden 3)
sys_est = n4sid(datos, 3, opt)

% validación rápida (comparar modelo vs datos reales)
figure(2);
compare(datos, sys_est);
grid on
grid minor

