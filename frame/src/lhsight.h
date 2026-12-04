// lhsight (Steam Frame): the camera reader lhsyncd runs in a child process, see lhsight.c
#pragma once

// lines on stdout until XRService or its buffers change; returns the exit status. cameras: bit k set reads camera k
// (none set: all four)
int lhsight_main(unsigned cameras);
// signal handler: SIGUSR1 reads the other cameras as well, SIGUSR2 only those lhsight_main was given
void lhsight_lower(int sig);
