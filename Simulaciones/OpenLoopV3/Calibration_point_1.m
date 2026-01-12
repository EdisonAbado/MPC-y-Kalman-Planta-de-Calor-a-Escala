
% 1. Definir el nombre del archivo
archivo1 = 'Data_RAW_LOW_18-0C_teleplot_2025-12-26_12-1.csv';

archivo2 = 'Data_RAW_HIGH_82-0C_teleplot_2025-12-26_12-50.csv';

% 2. Leer el archivo CSV
% 'Delimiter', ';' especifica que los datos se separan por punto y coma.
% NOTA: Si tus decimales usan coma (ej: 45,6) en lugar de punto (45.6),
% descomenta la parte de 'DecimalSeparator'.
data1 = readmatrix(archivo1, 'Delimiter', ';'); %, 'DecimalSeparator', ',');
data2 = readmatrix(archivo2, 'Delimiter', ';'); %, 'DecimalSeparator', ',');

% Si readmatrix falla (versiones viejas de MATLAB), usa csvread o dlmread:
% data = dlmread(archivo, ';', 1, 0); % El '1' salta la cabecera si existe

% 3. Extraer las columnas crudas (incluyen los NaNs/vacíos)
% La columna 1 se ignora (tiempo)
estado_v1 = data1(:, 2); % Columna 2
Temp1_raw_v1 = data1(:, 3); % Columna 3
Temp2_raw_v1 = data1(:, 4); % Columna 3
PWM_fan1_raw_v1 = data1(:, 5);
PWM_fan2_raw_v1 = data1(:, 6);
PWM_Tip1_raw_v1 = data1(:, 7);
PWM_Tip2_raw_v1 = data1(:, 8);

estado_v2 = data2(:, 2); % Columna 2
Temp1_raw_v2 = data2(:, 3); % Columna 3
Temp2_raw_v2 = data2(:, 4); % Columna 3
PWM_fan1_raw_v2 = data2(:, 5);
PWM_fan2_raw_v2 = data2(:, 6);
PWM_Tip1_raw_v2 = data2(:, 7);
PWM_Tip2_raw_v2 = data2(:, 8);



% 4. Limpiar los arreglos unidimensionales
% Usamos la función 'isnan' para encontrar qué filas NO son vacías (~)
% y nos quedamos solo con los datos reales.

sensor1_v1 = Temp1_raw_v1(~isnan(Temp1_raw_v1));
sensor2_v1 = Temp2_raw_v1(~isnan(Temp2_raw_v1));
promedio_sensor1_v1 = mean(sensor1_v1);
promedio_sensor2_v1 = mean(sensor2_v1);

PWM_Tip1_v1 = PWM_Tip1_raw_v1(~isnan(PWM_Tip1_raw_v1));
PWM_Tip2_v1 = PWM_Tip2_raw_v1(~isnan(PWM_Tip2_raw_v1));

sensor1_v2 = Temp1_raw_v2(~isnan(Temp1_raw_v2));
sensor2_v2 = Temp2_raw_v2(~isnan(Temp2_raw_v2));
promedio_sensor1_v2 = mean(sensor1_v2);
promedio_sensor2_v2 = mean(sensor2_v2);

PWM_Tip1_v2 = PWM_Tip1_raw_v2(~isnan(PWM_Tip1_raw_v2));
PWM_Tip2_v2 = PWM_Tip2_raw_v2(~isnan(PWM_Tip2_raw_v2));

% --- Verificación ---
fprintf('Proceso completado.\n');
fprintf('Datos leídos en un minuto: %d\n', length(sensor1_v1));
fprintf('Promedio del sensor 1 a 18.0 C^o: %d\n', promedio_sensor1_v1);
fprintf('Promedio del sensor 2 a 18.0 C^o: %d\n', promedio_sensor2_v1);
fprintf('Promedio del sensor 1 a 82.0 C^o: %d\n', promedio_sensor1_v2);
fprintf('Promedio del sensor 2 a 82.0 C^o: %d\n', promedio_sensor2_v2);

NumDatos1 = length(sensor1_v1); %para el caso de transformación de tabla a 
% datos, se usa las llaves {...} en vez de paréntesis
T_s = 1/10;

tiempo_final= (NumDatos1 - 1) * T_s; 

Tiempo1 = linspace(0, tiempo_final, NumDatos1)'; %Se usa la comilla simple ' para la transpuesta del arreglo

fprintf('Datos de tiempo: %d\n', length(Tiempo1));

% Opcional: Graficar para verificar
figure;
subplot(2,2,1);
plot(Tiempo1, sensor1_v1, 'LineWidth',2);
title('Datos del LM35DZ 1');
grid on;
grid minor;
hold on;
plot(Tiempo1, sensor1_v2, 'LineWidth',2);
legend('T=18.0 C^o', 'T = 82.0 C^o');
xlabel('Tiempo (s)');
ylabel('PWM de 12 bits');


subplot(2,2,2);
plot(Tiempo1, PWM_Tip1_v1, 'LineWidth',2);
title('Datos del PWM del TIP31C 1');
grid on;
grid minor;
hold on;
plot(Tiempo1, PWM_Tip1_v2, 'LineWidth',2);
legend('T=18.0 C^o', 'T = 82.0 C^o');
xlabel('Tiempo (s)');
ylabel('PWM de 12 bits');

subplot(2,2,3);
plot(Tiempo1, sensor2_v1, 'LineWidth',2);
title('Datos del LM35DZ 2');
grid on;
grid minor;
hold on;
plot(Tiempo1, sensor2_v2, 'LineWidth',2);
legend('T=18.0 C^o', 'T = 82.0 C^o');
xlabel('Tiempo (s)');
ylabel('PWM de 12 bits');

subplot(2,2,4);
plot(Tiempo1, PWM_Tip2_v1, 'LineWidth',2);
title('Datos del PWM del TIP31C 2');
grid on;
grid minor;
hold on;
plot(Tiempo1, PWM_Tip2_v2, 'LineWidth',2);
legend('T=18.0 C^o', 'T = 82.0 C^o');
xlabel('Tiempo (s)');
ylabel('PWM de 12 bits');
