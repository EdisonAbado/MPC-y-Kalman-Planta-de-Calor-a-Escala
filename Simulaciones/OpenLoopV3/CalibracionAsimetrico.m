%% Script de Calibración de Sensores Térmicos (LM35 + ADC)
% regresión por Mínimos Cuadrados y Transferencia de Pendiente

% datos Experimentales (Sensor 1 - Caracterizado) 
% T_ref: lttemperatura medida con patrón externo [°C]
T_ref = [20.0; 33.5; 39.7; 61.0; 80.0; 95.0];
% ADC_s1: lectura digital promedio del Sensor 1
ADC_s1 = [1455.8; 1365.6; 1327.4; 1203.8; 1070.1; 937.67];

% datos de Punto Único (Sensor 2 - No caracterizado totalmente)
% Asumimos estado estable a temperatura ambiente para calibrar el offset
T_amb = 20.0; % Temperatura ambiente conocida
ADC_s2_amb = 1698.1; % Lectura del Sensor 2 a T_amb (PWM=0)

% modelo Matemático: T = m * ADC + b
% obtener la sensibilidad del sistema (m) usando Sensor 1
% Usamos polyfit de orden 1 (regresión Lineal por Mínimos Cuadrados)
p = polyfit(ADC_s1, T_ref, 1);
m_global = p(1); % pendiente [°C / ADC]
b_s1 = p(2); % Offset Sensor 1

% calcular Offset específico para Ssensor 2
% T_amb = m_global * ADC_s2_amb + b_s2
% despejando b_s2:
b_s2 = T_amb - (m_global * ADC_s2_amb);

% visualización de Resultados ---
fprintf('=== PARÁMETROS DE CALIBRACIÓN ===\n');
fprintf('Sensibilidad del Sistema (m): %.6f °C/LSB\n', m_global);
fprintf('Offset Sensor 1 (b1): %.4f\n', b_s1);
fprintf('Offset Sensor 2 (b2): %.4f\n', b_s2);
fprintf('\n=== ECUACIONES FINALES ===\n');
fprintf('Sensor 1: T = (%.6f * ADC) + (%.4f)\n', m_global, b_s1);
fprintf('Sensor 2: T = (%.6f * ADC) + (%.4f)\n', m_global, b_s2);

% validación gráfica
figure(1); 
hold on;
% Datos S1
plot(ADC_s1, T_ref, 'ro', 'MarkerFaceColor','r', 'DisplayName','Datos Exp. S1');
fplot(@(x) m_global*x + b_s1, [min(ADC_s1)-100 max(ADC_s1)+100], 'r-', 'DisplayName','Ajuste S1');
% Punto S2
plot(ADC_s2_amb, T_amb, 'bs', 'MarkerFaceColor','b', 'DisplayName','Ref. Amb. S2');
fplot(@(x) m_global*x + b_s2, [min(ADC_s1)-100 max(ADC_s2_amb)+100], 'b--', 'DisplayName','Modelo S2 (Inferido)');

title('Curvas Características Estáticas (Sensibilidad Compartida)');
xlabel('Valor Digital (ADC)'); 
ylabel('Temperatura (°C)');
legend('Location','best'); 
grid on; 
grid minor
set(gca, 'XDir','reverse');