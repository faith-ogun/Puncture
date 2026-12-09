/*
 * secpol_probe - try to reach each Puncture device and the guard, and report what
 * the security policy allowed. Run it under a type to see what that type may do:
 *
 *     on -T puncture_planner_t secpol_probe
 *
 * It only opens and closes: it writes nothing and moves nothing.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/dispatch.h>
#include <sys/neutrino.h>

static int report(const char *what, int fd)
{
    if (fd == -1) {
        printf("%-34s refused (%s)\n", what, strerror(errno));
        return 1;
    }
    printf("%-34s allowed\n", what);
    return 0;
}

int main(void)
{
    int fd;

    fd = open("/dev/needle", O_WRONLY);
    report("open /dev/needle to write", fd);
    if (fd != -1) close(fd);

    fd = open("/dev/needle", O_RDONLY);
    report("open /dev/needle to read", fd);
    if (fd != -1) close(fd);

    fd = open("/dev/force", O_RDONLY);
    report("open /dev/force to read", fd);
    if (fd != -1) close(fd);

    fd = name_open("puncture_guard", 0);
    report("connect to the guard", fd);
    if (fd != -1) name_close(fd);

    return 0;
}
