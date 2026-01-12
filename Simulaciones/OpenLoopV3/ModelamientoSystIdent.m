clear
clc

% 1. Definir el nombre del archivo
archivo1 = 'Data_RAW_Sim_V1_teleplot_2025-12-26_23-24.csv';


% 2. Leer el archivo CSV
% 'Delimiter', ';' especifica que los datos se separan por punto y coma.
% NOTA: Si tus decimales usan coma (ej: 45,6) en lugar de punto (45.6),
% descomenta la parte de 'DecimalSeparator'.
data1 = readmatrix(archivo1, 'Delimiter', ';'); %, 'DecimalSeparator', ',');

% Si readmatrix falla (versiones viejas de MATLAB), usa csvread o dlmread:
% data = dlmread(archivo, ';', 1, 0); % El '1' salta la cabecera si existe

% 3. Extraer las columnas crudas (incluyen los NaNs/vacíos)
% La columna 1 se ignora (tiempo)

Temp1_raw_v1 = data1(10:end, 4); % Columna 3
Temp2_raw_v1 = data1(10:end, 5); % Columna 3
PWM_fan1_raw_v1 = data1(10:end, 6);
PWM_fan2_raw_v1 = data1(10:end, 7);
PWM_Tip1_raw_v1 = data1(10:end, 8);
PWM_Tip2_raw_v1 = data1(10:end, 9);




% 4. Limpiar los arreglos unidimensionales
% Usamos la función 'isnan' para encontrar qué filas NO son vacías (~)
% y nos quedamos solo con los datos reales.

sensor1_v1 = Temp1_raw_v1(~isnan(Temp1_raw_v1));
sensor2_v1 = Temp2_raw_v1(~isnan(Temp2_raw_v1));

PWM_fan1_v1 = PWM_fan1_raw_v1(~isnan(PWM_fan1_raw_v1));
PWM_fan2_v1 = PWM_fan2_raw_v1(~isnan(PWM_fan2_raw_v1));

PWM_Tip1_v1 = PWM_Tip1_raw_v1(~isnan(PWM_Tip1_raw_v1));
PWM_Tip2_v1 = PWM_Tip2_raw_v1(~isnan(PWM_Tip2_raw_v1));


% --- Verificación ---
fprintf('Proceso completado.\n');
fprintf('Datos leídos en un minuto: %d\n', length(sensor1_v1));

NumDatos1 = length(sensor2_v1); %para el caso de transformación de tabla a 
% datos, se usa las llaves {...} en vez de paréntesis
T_s = 1;

tiempo_final= (NumDatos1 - 1) * T_s; 

Tiempo1 = linspace(0, tiempo_final, NumDatos1)'; %Se usa la comilla simple ' para la transpuesta del arreglo


U_total = [PWM_fan1_v1, PWM_fan2_v1, PWM_Tip1_v1, PWM_Tip2_v1];
Y_total = [sensor1_v1, sensor2_v1];

datos = iddata(Y_total, U_total, T_s);

datos.InputName  = {'PWM de ventilador 1', 'PWM de ventilador 2', 'PWM de BJT 1', 'PWM de BJT 2'}; % Tus nombres reales
datos.OutputName = {'Temperatura de LM35 1', 'Temperatura de LM35 2'}; % Tus nombres reales
datos.TimeUnit   = 'seconds';

n4sid(datos);

opciones = n4sidOptions('Focus', 'simulation'); % Mejor para MPC que 'prediction'
sys_mimo = n4sid(datos, 4, opciones);



% Esto genera solo la gráfica de valores singulares para que elijas 'n' visualmente
% y devuelve el modelo con el orden que seleccionaste con el mouse.
% sys_mimo = n4sid(data, 'best');



fprintf('Datos de tiempo: %d\n', length(Tiempo1));

% Opcional: Graficar para verificar
figure;
subplot(2,2,1);
plot(Tiempo1, PWM_fan1_v1, 'LineWidth',2);
title('Datos de PWM de Ventiladores');
grid on;
grid minor;
hold on;
plot(Tiempo1, PWM_fan2_v1, '--',  'LineWidth',2);
legend('PWM de ventilador 1', 'PWM de ventilador 2');
xlabel('Tiempo (s)');
ylabel('PWM de 12 bits');


subplot(2,2,2);
plot(Tiempo1, PWM_Tip1_v1, 'LineWidth',2);
title('Datos de PWM de los BJT TIP31C');
grid on;
grid minor;
hold on;
plot(Tiempo1, PWM_Tip2_v1, '--', 'LineWidth',2);
legend('PWM del TIP31C 1', 'PWM del TIP31C 2');
xlabel('Tiempo (s)');
ylabel('PWM de 12 bits');

subplot(2,2,3);
plot(Tiempo1, sensor1_v1, 'LineWidth',2);
title('Datos del LM35DZ Acondicionado 1');
grid on;
grid minor;
legend('Señal de Salida 1');
xlabel('Tiempo (s)');
ylabel('Grados C^o');

subplot(2,2,4);
plot(Tiempo1, sensor2_v1, 'LineWidth',2);
title('Datos del LM35DZ Acondicionado 2');
grid on;
grid minor;
legend('Señal de Salida 2');
xlabel('Tiempo (s)');
ylabel('Grados C^o');
