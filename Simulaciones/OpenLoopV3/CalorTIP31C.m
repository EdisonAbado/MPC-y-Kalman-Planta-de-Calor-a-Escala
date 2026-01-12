% CARACTERIZACIÓN TÉRMICA INTEGRAL (Fusión y Validación) 
clc; clear; close all;

% CONSTANTES DEL SISTEMA
Vce = 12.0; % Tensión Colector-Emisor (V)
T_amb_Real = 20.0; % Temperatura Ambiente Real Estimada (°C)
Offset_Termopar = 5.0; % Corrección aplicada al termopar (+5°C)
R_thetaJA_Datasheet = 62.5; 

%INGRESO DE DATOS

% Termómetro Médico (Referencia de Precisión
% [PWM110, PWM120, PWM150, PWM160]
I_medico_mA = [18, 20, 25, 27];
T_medico_C  = [33.5, 34.9, 39.7, 40.8]; 

% Termopar UT89X (Rango Amplio + Puntos de Control) 
 
%  ambiente (0mA -> 15°C)
%  cruce con médico (25mA -> 35°C) 
%  puntos de alta potencia
I_termopar_mA  = [0,   25, 52, 79, 109, 140];
T_termopar_raw = [15,  35, 56, 75, 90, 112]; % Lecturas crudas sin corregir

% aplicamos la corrección de offset
T_termopar_corregida = T_termopar_raw + Offset_Termopar;

% FUSIÓN DE DATOS (Todos los puntos válidos para la regresión)
I_total_mA = [I_medico_mA, I_termopar_mA];
T_total_C  = [T_medico_C, T_termopar_corregida];

% MODELADO ESTADÍSTICO
% regresión Lineal: T = m*I + b
[p, S] = polyfit(I_total_mA, T_total_C, 1); 
m_slope = p(1);      
b_intercept = p(2);  

% cálculo de R^2 (Calidad del ajuste)
y_fit = polyval(p, I_total_mA);
yresid = T_total_C - y_fit;
SSresid = sum(yresid.^2);
SStotal = (length(T_total_C)-1) * var(T_total_C);
rsq = 1 - SSresid/SStotal;

% resistencia Térmica Experimental
R_theta_Exp = (m_slope * 1000) / Vce;

I_plot = 0:1:160; 
T_model_exp = polyval(p, I_plot);
T_model_teo = T_amb_Real + ( (I_plot/1000) * Vce * R_thetaJA_Datasheet );


figure('Position', [100, 100, 900, 600]);
hold on; grid on;

% curvas de Tendencia --
plot(I_plot, T_model_teo, '--b', 'LineWidth', 1.5, 'DisplayName', 'Teórica Datasheet (Ideal)');
plot(I_plot, T_model_exp, '-r', 'LineWidth', 2, 'DisplayName', ['Ajuste Experimental (R_{\theta}=' num2str(R_theta_Exp, '%.1f') ')']);

% puntos Termómetro Médico
plot(I_medico_mA, T_medico_C, 'go', 'MarkerFaceColor', 'g', 'MarkerSize', 9, ...
    'DisplayName', 'Termómetro Médico (Ref)');

% puntos Termopar (Raw vs Corregido) 
% Graficamos los puntos crudos en gris pequeño para mostrar el "antes"
plot(I_termopar_mA, T_termopar_raw, 'x', 'Color', 'm', 'DisplayName', 'Termopar Crudo (Lectura Real)');
% Graficamos los corregidos
plot(I_termopar_mA, T_termopar_corregida, 'bs', 'MarkerFaceColor', 'c', 'MarkerSize', 7, ...
    'DisplayName', 'Termopar Corregido (+5°C)');

% resaltar el punto de coincidencia (25mA)
plot(25, 39.7, 'ko', 'MarkerSize', 12, 'LineWidth', 1.5, 'DisplayName', 'Punto de Cruce (Validación)');

% -- Detalles --
title({'Caracterización Térmica TIP31C: Validación de Sensores', ...
       ['Linealidad R^2 = ' num2str(rsq, '%.4f')]}, 'FontSize', 12);
xlabel('Corriente de Colector (mA)', 'FontSize', 11);
ylabel('Temperatura (°C)', 'FontSize', 11);
legend('Location', 'NorthWest');
ylim([10 130]); xlim([0 160]);

% -- Texto de Resultados --
str = {['R_{\theta JA} Exp: ' num2str(R_theta_Exp, '%.2f') ' °C/W'], ...
       ['T_{amb} Extrapolada: ' num2str(b_intercept, '%.1f') ' °C'], ...
       ['Offset Validado: ' num2str(Offset_Termopar) ' °C']};
annotation('textbox', [0.6 0.15 0.25 0.15], 'String', str, 'FitBoxToText', 'on', 'BackgroundColor', 'w');

% 7. CONSOLA
fprintf(' VALIDACIÓN DE SENSORES\n');
fprintf('Comparación en 25mA (PWM 150):\n');
fprintf('  - Médico: %.1f °C\n', 39.7);
fprintf('  - Termopar (Corregido): %.1f °C (Lectura 35 + 5)\n', 35+5);
fprintf('  - Diferencia residual: %.1f °C\n', abs(39.7 - 40));
fprintf('\n--- RESULTADOS GLOBALES ---\n');
fprintf('R^2 (Bondad de ajuste): %.4f\n', rsq);
fprintf('Resistencia Térmica Final: %.2f °C/W\n', R_theta_Exp);