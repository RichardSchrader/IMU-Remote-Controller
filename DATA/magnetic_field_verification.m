#Projeto IMU Remote Controller 06/12/2018
#Richard Schrader

# Run 'pkg load signal' on the octave prompt

A=load("mag_sphere.log");

mRes = 10*2*4912/(2^16 -1); # Sensor scale range: +-4912uT = +-49120mG, 16 bits ADC
ROMmagCalibration = [1.20, 1.20, 1.16]; # Factory calibration Values read from AK8963 ROM

mag_x=A(:,1);
mag_y=A(:,2);
mag_z=A(:,3);

plot3(mag_x, mag_y, mag_z,"+"); # Plot RAW data from magnetometer

max_mag_x = max(mag_x);
min_mag_x = min(mag_x);
max_mag_y = max(mag_y);
min_mag_y = min(mag_y);
max_mag_z = max(mag_z);
min_mag_z = min(mag_z);

# Raw data for hard iron offset
mag_x_hard_iron_offset = (max_mag_x + min_mag_x)/2;
mag_y_hard_iron_offset = (max_mag_y + min_mag_y)/2;
mag_z_hard_iron_offset = (max_mag_z + min_mag_z)/2;

# Engineering values (mG) for hard iron offset (1uT = 10mG)
mag_x_hard_iron_offset *= mRes * ROMmagCalibration(1,1);
mag_y_hard_iron_offset *= mRes * ROMmagCalibration(1,2);
mag_z_hard_iron_offset *= mRes * ROMmagCalibration(1,3);

mag_x_corrected = mag_x * mRes * ROMmagCalibration(1,1) - mag_x_hard_iron_offset;
mag_y_corrected = mag_y * mRes * ROMmagCalibration(1,2) - mag_y_hard_iron_offset;
mag_z_corrected = mag_z * mRes * ROMmagCalibration(1,3) - mag_z_hard_iron_offset;

figure;
plot3(mag_x_corrected, mag_y_corrected, mag_z_corrected,"+"); # Plot magnetic measures with hard iron offset

avg_delta_x = (max_mag_x - min_mag_x)/2;
avg_delta_y = (max_mag_y - min_mag_y)/2;
avg_delta_z = (max_mag_z - min_mag_z)/2;

avg_delta = (avg_delta_x + avg_delta_y + avg_delta_z)/3;

scale_x = avg_delta/avg_delta_x;
scale_y = avg_delta/avg_delta_y;
scale_z = avg_delta/avg_delta_z;

mag_x_corrected_soft_iron = mag_x_corrected * scale_x;
mag_y_corrected_soft_iron = mag_y_corrected * scale_y;
mag_z_corrected_soft_iron = mag_z_corrected * scale_z;

figure;
plot3(mag_x_corrected_soft_iron, mag_y_corrected_soft_iron, mag_z_corrected_soft_iron, "+"); # Plot magnetic measures with hard iron offset and soft iron adjustments

# Plot magnetic measures projected on XY, XZ and YZ planes
# Note: They would be cocentric circles with same radius
figure;
plot(mag_x_corrected_soft_iron,mag_y_corrected_soft_iron, "+r");
hold on;
plot(mag_x_corrected_soft_iron,mag_z_corrected_soft_iron, "og");
plot(mag_y_corrected_soft_iron,mag_z_corrected_soft_iron, "sb");
hold off;
