// gungnir-sim: the firmware with a pretend head, in real time, on a pseudo
// serial port. Lets rotctld and gpredict be tried without hardware.
#include "sim.h"
#include "easycomm.h"
#include "head.h"
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

int main(void) {
    int fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) return perror("pty"), 1;
    const char *name = ptsname(fd);
    int keep = open(name, O_RDWR | O_NOCTTY); // stays open between clients
    struct termios t;
    tcgetattr(keep, &t);
    cfmakeraw(&t);
    tcsetattr(keep, TCSANOW, &t);
    fcntl(fd, F_SETFL, O_NONBLOCK);

    sim_reset();
    sim_run(1500);
    sim_cmd("!CAL AZ 0");
    sim_cmd("!CAL EL 0");
    sim_run(1500);
    printf("Simulated head on %s\nTry: rotctld -m 202 -r %s\n", name, name);
    fflush(stdout);

    char line[128];
    size_t n = 0;
    struct timespec last, now;
    clock_gettime(CLOCK_MONOTONIC, &last);
    for (;;) {
        usleep(2000);
        clock_gettime(CLOCK_MONOTONIC, &now);
        long ms = (now.tv_sec - last.tv_sec) * 1000 + (now.tv_nsec - last.tv_nsec) / 1000000;
        if (ms > 0) {
            sim_run(ms > 100 ? 100 : (uint32_t)ms);
            last = now;
        }
        char c;
        while (read(fd, &c, 1) == 1) {
            if (c == '\n' || c == '\r') {
                line[n] = 0;
                n = 0;
                const char *r = sim_cmd(line);
                if (*r && write(fd, r, strlen(r)) < 0) perror("write");
            } else if (n < sizeof line - 1) line[n++] = c;
        }
    }
}
