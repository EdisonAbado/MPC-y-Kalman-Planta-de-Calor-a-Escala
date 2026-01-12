file = readmatrix('F0006CH2.csv');
Time1 = file(: , 4);
Volt1 = file(: , 5);
figure(1)
plot(Time1, Volt1, 'LineWidth',1);
grid on
grid minor
hold on

Time11 = file(251:2500 , 4);
Volt11 = file(252:2500 , 5);