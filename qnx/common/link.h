/*
 * link.h - small helpers shared by rm_force and rm_needle:
 * a TCP connection out to the bridge, a monotonic clock, and thread priority.
 */
#ifndef PUNCTURE_LINK_H
#define PUNCTURE_LINK_H

#include <stdint.h>

/* Connect to host:port over TCP with Nagle's delay turned off.
 * Returns a socket descriptor, or -1 with errno set. */
int link_connect(const char *host, int port);

/* CLOCK_MONOTONIC in nanoseconds. */
uint64_t link_now_ns(void);

/* Give the calling thread SCHED_FIFO at the given priority. Returns 0 or an errno value. */
int link_set_fifo(int priority);

#endif /* PUNCTURE_LINK_H */
