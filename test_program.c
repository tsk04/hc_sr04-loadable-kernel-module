/**
 * @file test_program.c
 * test program to demonstrate functionality of the program
 */
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <fcntl.h>
#include <string.h>

#define DEVICE_PATH "/dev/HC-SR04"
#define POLL_INTERVAL_US 100000  // 100ms, matches PRU measurement rate
#define POLL_COUNT 10

int main(int argc, char *argv[]){
    int fd, i;
    char buf[128];
    char calibration[64];
    ssize_t n;
    unsigned int sensor_id, distance;

    fd = open(DEVICE_PATH, O_RDWR);
    if (fd < 0) {
        perror("open");
        return 1;
    }

    // calibrate at starup if value passed
    if (argc > 1) {
        unsigned int speed = atoi(argv[1]);
        char cmd[16];
        int len = snprintf(cmd, sizeof(cmd), "%u", speed);
        if (write(fd, cmd, len) < 0) { perror("write (calibration)"); }
        else { printf("Calibration set: speed_of_sound = %u us/m\n", speed); }
    } else {
        printf("Enter c value: ");
        if (fgets(calibration, 64, stdin) == NULL) { calibration[0] = '\0'; }
        calibration[strcspn(calibration, "\n")] = '\0';
        if (strlen(calibration) > 0) {
            if (write(fd, calibration, strlen(calibration)) < 0) { perror("write (calibration)"); }
            else { printf("Calibration set: speed_of_sound = %s us/m\n", calibration); }
        } else { printf("Using default calibration\n"); }
    }
    printf("--Testing Sensor--\n");

    for (i = 0; i < POLL_COUNT; i++) {
        lseek(fd, 0, SEEK_SET);
        n = read(fd, buf, sizeof(buf) - 1);

        buf[n] = '\0';

        if (sscanf(buf, "SENSOR %u: %u cm", &sensor_id, &distance) == 2) { printf("%u | Sensor %u: %u cm\n", i, sensor_id, distance); } 
        else { printf("Raw: %s", buf); }

        usleep(POLL_INTERVAL_US); 
    }

    close(fd);
    return 0;
}