clear; clc; close all;

%% Import Data
data = readtable('flight_0000.csv'); % change  to file you want

% Convert timestamps from microseconds to elapsed seconds
t = (data.time_us - data.time_us(1)) / 1e6;

%% Altitude
figure;
plot(t, data.raw_altitude_ft, 'Color', [0.7 0.8 0.9]);
hold on;
plot(t, data.filtered_altitude_ft, 'b', 'LineWidth', 1.2);
plot(t, data.highest_altitude_ft, 'r', 'LineWidth', 1.5);

xlabel('Time (s)');
ylabel('Altitude (ft)');
title('Altitude vs. Time');
legend('Raw Altitude', 'Filtered Altitude', 'Highest Altitude');
grid on;
xlim([0 t(end)]);

%% Pressure
figure;
plot(t, data.pressure_kPa);
xlabel('Time (s)');
ylabel('Pressure (kPa)');
title('Pressure vs. Time');
grid on;
xlim([0 t(end)]);

%% Temperature
figure;
plot(t, data.temperature_C);
xlabel('Time (s)');
ylabel('Temperature (°C)');
title('Temperature vs. Time');
grid on;
xlim([0 t(end)]);

%% Filtered Altitude Only
figure;
plot(t, data.filtered_altitude_ft, 'LineWidth', 1.2);
xlabel('Time (s)');
ylabel('Altitude (ft)');
title('Filtered Altitude vs. Time');
grid on;
xlim([0 t(end)]);

%% Recording Statistics
fprintf('Duration: %.2f s\n', t(end));
fprintf('Total samples: %d\n', height(data));
fprintf('Average sampling rate: %.2f Hz\n', (height(data)-1)/t(end));
fprintf('Maximum filtered altitude: %.2f ft\n', max(data.filtered_altitude_ft));
fprintf('Minimum filtered altitude: %.2f ft\n', min(data.filtered_altitude_ft));
fprintf('Raw altitude standard deviation: %.2f ft\n', std(data.raw_altitude_ft));
fprintf('Filtered altitude standard deviation: %.2f ft\n', std(data.filtered_altitude_ft));