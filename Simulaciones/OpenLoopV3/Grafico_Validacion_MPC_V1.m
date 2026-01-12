clc
clear
% definir el nombre del archivo
% Sean costo de actuadores BJT rTIP y de ventiladores rFAN, ganancias de
% kalman qK y rK
% COSTOS DE ERROR (Q) constantes
% weight_error_T1 = 100; 
% weight_error_T2 = 100; 
archivo2 = 'teleplot_2026-1-4_10-39-Validacion-Rbjt01-Rfan20.csv'; %qK = 0.5; rK = 20; rTIP = 0.1, rFAN = 20;
archivo5 = 'teleplot_2026-1-4_11-2_ValidacionRbjt1Rfan5.csv'; %qK = 0.5; rK = 20; rTIP = 1, rFAN = 5;
archivo1 = 'teleplot_2026-1-4_11-27rbjt1rfan10gk01kr20.csv'; %qK = 0.1; rK = 20; rTIP = 1, rFAN = 20;
archivo4 = 'teleplot_2026-1-4_14-1qk05rk25rtip15rfan30.csv'; %qK = 0.5; rK = 25; rTIP = 15, rFAN = 30;
% archivo1 = 'teleplot_2026-1-2_10-3_Beta2.csv';


% leer el archivo CSV
% 'Delimiter', ';' especifica que los datos se separan por punto y coma.
data1 = readmatrix(archivo1, 'Delimiter', ';'); 

% extraer las columnas crudas (incluyen los NaNs/vacíos)


% % PAra archivo 1
% error1 = data1(5:end, 7);
% error2 = data1(15:end, 8);
% offset1 = data1(10:end, 3);
% offset2 = data1(10:end, 4);
% Temp1_raw_v1 = data1(10:end, 5); % columna 7
% Temp2_raw_v1 = data1(10:end, 6); % columna 8
% PWM_fan1_raw_v1 = data1(20:end, 11);
% PWM_fan2_raw_v1 = data1(20:end, 12);
% PWM_Tip1_raw_v1 = data1(20:end, 9);
% PWM_Tip2_raw_v1 = data1(20:end, 10);

% %PAra archivo 2
% error1 = data1(15:end, 7);
% error2 = data1(15:end, 8);
% offset1 = data1(10:end, 3);
% offset2 = data1(10:end, 4);
% Temp1_raw_v1 = data1(10:end, 5); % columna 7
% Temp2_raw_v1 = data1(10:end, 6); % columna 8
% PWM_fan1_raw_v1 = data1(20:end, 11);
% PWM_fan2_raw_v1 = data1(20:end, 12);
% PWM_Tip1_raw_v1 = data1(15:end, 9);
% PWM_Tip2_raw_v1 = data1(20:end, 10);

% PAra archivo 3
error1 = data1(15:end, 7);
error2 = data1(15:end, 8);
offset1 = data1(10:end, 3);
offset2 = data1(10:end, 4);
Temp1_raw_v1 = data1(10:end, 5); % columna 7
Temp2_raw_v1 = data1(10:end, 6); % columna 8
PWM_fan1_raw_v1 = data1(20:end, 11);
PWM_fan2_raw_v1 = data1(20:end, 12);
PWM_Tip1_raw_v1 = data1(15:end, 9);
PWM_Tip2_raw_v1 = data1(20:end, 10);

% % PAra archivo 4
% error1 = data1(15:end, 7);
% error2 = data1(20:end, 8);
% offset1 = data1(20:end, 3);
% offset2 = data1(20:end, 4);
% Temp1_raw_v1 = data1(20:end, 5); % columna 7
% Temp2_raw_v1 = data1(20:end, 6); % columna 8
% PWM_fan1_raw_v1 = data1(20:end, 11);
% PWM_fan2_raw_v1 = data1(20:end, 12);
% PWM_Tip1_raw_v1 = data1(20:end, 9);
% PWM_Tip2_raw_v1 = data1(20:end, 10);

% limpiar los arreglos unidimensionales
% definir factores de escala
SCALE_PWM = 1;
SCALE_TEMP = 1;


error1v1 = error1(~isnan(error1));
error2v1 = error2(~isnan(error2));

target1 = offset1(~isnan(offset1));
target2 = offset2(~isnan(offset2));

sensor1_raw = Temp1_raw_v1(~isnan(Temp1_raw_v1));
sensor2_raw = Temp2_raw_v1(~isnan(Temp2_raw_v1));
pwm_fan1_raw = PWM_fan1_raw_v1(~isnan(PWM_fan1_raw_v1));
pwm_fan2_raw = PWM_fan2_raw_v1(~isnan(PWM_fan2_raw_v1));
pwm_tip1_raw = PWM_Tip1_raw_v1(~isnan(PWM_Tip1_raw_v1));
pwm_tip2_raw = PWM_Tip2_raw_v1(~isnan(PWM_Tip2_raw_v1));

% raw a grados C
sensor1_c = (-0.147812)*sensor1_raw + 236.1915;
sensor2_c = (-0.147812)*sensor2_raw + 270.9991;

sensor1_v1 = sensor1_raw/SCALE_TEMP;
sensor2_v1 = sensor2_raw/SCALE_TEMP;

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
plot(Tiempo1, sensor2_v1,  'LineWidth', 1, 'DisplayName', 'Sensor 2 (V1)');
hold on;
plot(Tiempo1, target1, '-.',  'LineWidth', 1, 'DisplayName', 'Target 1');
hold on;
plot(Tiempo1, target2, '-.',  'LineWidth', 1, 'DisplayName', 'Target 2');
hold on;
title('Respuesta del Sistema: Temperatura');
ylabel('Grados Celcius');
legend('show', 'Location', 'southeast');
grid on; 
grid minor;
% ylim([20 60]); 

% calentadores/TIPs
subplot(3,1,2); 
stairs(Tiempo1, PWM_Tip1_v1, 'LineWidth', 1, 'DisplayName', 'PWM Tip 1');
hold on;
stairs(Tiempo1, PWM_Tip2_v1, 'LineWidth', 1, 'DisplayName', 'PWM Tip 2');
hold on;
stairs(Tiempo1, PWM_fan1_v1, '-.','LineWidth', 1, 'DisplayName', 'PWM Fan 1');
hold on;
stairs(Tiempo1, PWM_fan2_v1, '-.', 'LineWidth', 1, 'DisplayName', 'PWM Fan 2');
hold on;
title('Señales de Control: Calentadores (TIP31C) y Ventiladores');
ylabel('PWM');
legend('show', 'Location', 'northeast');
grid on; 
grid minor;

% calentadores/TIPs
subplot(3,1,3); 
stairs(Tiempo1, error1v1, 'LineWidth', 1, 'DisplayName', 'Error sensor 1');
hold on;
stairs(Tiempo1, error2v1, 'LineWidth', 1, 'DisplayName', 'Error sensor 2');
hold on;
title('Error en la salida');
ylabel('Grados Celcius');
legend('show', 'Location', 'northeast');
grid on; 
grid minor;

rmse_1 = sqrt(mean(error1v1.^2))
rmse_2 = sqrt(mean(error2v1.^2))
rmse_global = sqrt(mean(error1v1.^2 + error2v1.^2))

