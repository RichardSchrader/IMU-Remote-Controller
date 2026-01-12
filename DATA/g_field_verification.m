#Projeto IMU Remote Controller 19/12/2018
#Richard Schrader

# Run 'pkg load signal' on the octave prompt

A=load("g_sphere.log");

gRes = 2*2/(2^16 -1); # Sensor scale range: +-2g, 16 bits ADC
aRes = 2 * 250/(2^16-1);
g_offset = 1/gRes; # 1g Raw value

accel_x=A(:,1);
accel_y=A(:,2);
accel_z=A(:,3);

plot3(accel_x, accel_y, accel_z,"."); # Plot RAW data from accelerometer

max_accel_x = max(accel_x);
min_accel_x = min(accel_x);
max_accel_y = max(accel_y);
min_accel_y = min(accel_y);
max_accel_z = max(accel_z);
min_accel_z = min(accel_z);

# Raw data for offset
accel_x_offset = (max_accel_x + min_accel_x)/2;
accel_y_offset = (max_accel_y + min_accel_y)/2;
accel_z_offset = (max_accel_z + min_accel_z)/2;

# Engineering values (g) for offset (g ~ 9.8 m/s2)
accel_x_offset *= gRes;
accel_y_offset *= gRes;
accel_z_offset *= gRes;

accel_x_corrected = accel_x * gRes - accel_x_offset;
accel_y_corrected = accel_y * gRes - accel_y_offset;
accel_z_corrected = accel_z * gRes - accel_z_offset;


figure;
plot3(accel_x_corrected, accel_y_corrected, accel_z_corrected,"."); # Plot g measures with offset

avg_delta_x = (max_accel_x - min_accel_x)/2;
avg_delta_y = (max_accel_y - min_accel_y)/2;
avg_delta_z = (max_accel_z - min_accel_z)/2;

avg_delta = (avg_delta_x + avg_delta_y + avg_delta_z)/3;

scale_x = avg_delta/avg_delta_x;
scale_y = avg_delta/avg_delta_y;
scale_z = avg_delta/avg_delta_z;

accel_x_corrected_factor = accel_x_corrected * scale_x;
accel_y_corrected_factor = accel_y_corrected * scale_y;
accel_z_corrected_factor = accel_z_corrected * scale_z;

figure;
plot3(accel_x_corrected_factor, accel_y_corrected_factor, accel_z_corrected_factor, "."); # Plot g measures with offset and factor adjustments

# Plot g measures projected on XY, XZ and YZ planes
# Note: They would be cocentric circles with same radius
figure;
plot(accel_x_corrected_factor,accel_y_corrected_factor, "+r");
hold on;
plot(accel_x_corrected_factor,accel_z_corrected_factor, "og");
plot(accel_y_corrected_factor,accel_z_corrected_factor, "sb");
hold off;
