/*
 * rm_smoke - a first check of /dev/force and /dev/needle together.
 *
 * It opens /dev/needle for writing (as the guard will), checks that a second
 * writer is refused, resumes, drives the pin at a fixed speed for a few seconds
 * while reading the newest force sample every 10 ms, then stops. At the end it
 * prints the status of both resource managers.
 *
 * Usage: rm_smoke [-s speed] [-t seconds] [-q] [-c]
 *   -q  print only the summary, not every 100th sample
 *   -c  only print the force link's counters (works while the guard holds /dev/needle)
 */
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <devctl.h>

#include "puncture_dev.h"

static int say(int fd, const char *line)
{
    ssize_t n = write(fd, line, strlen(line));
    if (n < 0) {
        return errno;
    }
    return 0;
}

int main(int argc, char *argv[])
{
    int speed = 40;
    int seconds = 3;
    int quiet = 0;
    int counters = 0;
    int c;
    while ((c = getopt(argc, argv, "s:t:qc")) != -1) {
        switch (c) {
        case 's': speed = atoi(optarg); break;
        case 't': seconds = atoi(optarg); break;
        case 'q': quiet = 1; break;
        case 'c': counters = 1; break;
        default:
            fprintf(stderr, "usage: rm_smoke [-s speed] [-t seconds] [-q] [-c]\n");
            return 2;
        }
    }

    int force = open("/dev/force", O_RDONLY);
    if (force == -1) {
        perror("open /dev/force");
        return 1;
    }
    if (counters) {
        force_status_t fs;
        memset(&fs, 0, sizeof(fs));
        int rc = devctl(force, DCMD_FORCE_STATUS, &fs, sizeof(fs), NULL);
        if (rc != EOK) {
            fprintf(stderr, "devctl /dev/force: %s\n", strerror(rc));
            return 1;
        }
        printf("force:  connected=%" PRIu32 " total=%" PRIu64 " bad_lines=%" PRIu64 " seq_gaps=%" PRIu64 " reconnects=%" PRIu32 "\n",
               fs.connected, fs.total, fs.bad_lines, fs.seq_gaps, fs.reconnects);
        return 0;
    }
    int needle = open("/dev/needle", O_WRONLY);
    if (needle == -1) {
        perror("open /dev/needle");
        return 1;
    }
    int second = open("/dev/needle", O_WRONLY);
    printf("second writer refused: %s\n",
           (second == -1 && errno == EBUSY) ? "yes (EBUSY)" : "NO");
    if (second != -1) {
        close(second);
    }

    int rc = say(needle, "SPEED 10\n");
    printf("SPEED before RESUME refused: %s\n", rc == EPERM ? "yes (EPERM)" : "NO");

    rc = say(needle, "RESUME\n");
    if (rc != 0) {
        fprintf(stderr, "RESUME failed: %s\n", strerror(rc));
        return 1;
    }

    char cmd[32];
    snprintf(cmd, sizeof(cmd), "SPEED %d\n", speed);
    int loops = seconds * 100;
    int max_force = -1;
    int fresh = 0;
    uint32_t last_seq = 0;
    int have_seq = 0;
    for (int i = 0; i < loops; i++) {
        rc = say(needle, cmd);
        if (rc != 0) {
            fprintf(stderr, "write SPEED failed at loop %d: %s\n", i, strerror(rc));
            break;
        }
        force_latest_t fl;
        memset(&fl, 0, sizeof(fl));
        rc = devctl(force, DCMD_FORCE_LATEST, &fl, sizeof(fl), NULL);
        if (rc != EOK) {
            fprintf(stderr, "devctl FORCE_LATEST: %s\n", strerror(rc));
            break;
        }
        if (fl.valid) {
            if (!have_seq || fl.sample.seq != last_seq) {
                fresh++;
            }
            last_seq = fl.sample.seq;
            have_seq = 1;
            if (fl.sample.force_raw > max_force) {
                max_force = fl.sample.force_raw;
            }
            if (!quiet && i % 100 == 0) {
                printf("t=%3d0 ms seq=%" PRIu32 " force=%" PRId32 " piezo=%" PRId32 " age=%" PRIu64 " us\n",
                       i, fl.sample.seq, fl.sample.force_raw, fl.sample.piezo_raw, fl.age_ns / 1000u);
            }
        }
        struct timespec ts = { 0, 10 * 1000 * 1000 };
        nanosleep(&ts, NULL);
    }
    say(needle, "STOP\n");
    printf("polls with a new sample: %d of %d; highest force seen: %d\n", fresh, loops, max_force);

    force_status_t fs;
    needle_status_t ns;
    memset(&fs, 0, sizeof(fs));
    memset(&ns, 0, sizeof(ns));
    devctl(force, DCMD_FORCE_STATUS, &fs, sizeof(fs), NULL);
    devctl(needle, DCMD_NEEDLE_STATUS, &ns, sizeof(ns), NULL);
    printf("force:  connected=%" PRIu32 " total=%" PRIu64 " bad_lines=%" PRIu64 " seq_gaps=%" PRIu64 " reconnects=%" PRIu32 "\n",
           fs.connected, fs.total, fs.bad_lines, fs.seq_gaps, fs.reconnects);
    printf("needle: connected=%" PRIu32 " latched=%" PRIu32 " speed=%" PRId32 " writer=%" PRIu32 " heartbeating=%" PRIu32 " sent=%" PRIu64 "\n",
           ns.connected, ns.latched, ns.speed, ns.has_writer, ns.heartbeating, ns.commands_sent);

    close(needle);
    close(force);
    return 0;
}
