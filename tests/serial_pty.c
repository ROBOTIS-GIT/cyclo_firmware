/* Linux pseudo-terminal for testing the SDK's native baud changes. */
#define _GNU_SOURCE
#include <asm/termbits.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <unistd.h>

int main(void)
{
    int fd = posix_openpt(O_RDWR | O_NOCTTY);
    if (fd < 0 || grantpt(fd) || unlockpt(fd)) {
        perror("create pseudo-terminal");
        return 1;
    }
    const char *path = ptsname(fd);
    if (!path) {
        perror("ptsname");
        return 1;
    }
    setvbuf(stdout, NULL, _IOLBF, 0);
    puts(path);
    /* TCGETS2 reports numeric speeds even for nonstandard baud rates. */
    while (getchar() != EOF) {
        struct termios2 tty;
        if (ioctl(fd, TCGETS2, &tty)) {
            perror("TCGETS2");
            return 1;
        }
        printf("%u %u\n", tty.c_ispeed, tty.c_ospeed);
    }
    return close(fd);
}
