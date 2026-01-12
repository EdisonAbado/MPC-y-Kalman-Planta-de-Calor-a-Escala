file = readmatrix('2025-07-18_Rec001.txt');
Values = file(: , 1);
figure(1)
plot(Values, 'b--o', 'LineWidth',1);
xlim([75 105])
grid on
grid minor
hold on

%Time11 = file(251:2500 , 4);