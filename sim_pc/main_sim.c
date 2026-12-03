#ifndef _WIN32
#define _POSIX_C_SOURCE 200809L
#endif
#include "headless.h"
#include "sim_chassis.h"
#include "vofa_udp_bridge.h"
#include <signal.h>
#include <stdio.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#include <mmsystem.h>
#include <conio.h>
#else
#include <sys/select.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>
#endif

static volatile sig_atomic_t interrupted;
#ifdef _WIN32
static LARGE_INTEGER clock_frequency;
#else
static struct termios original_terminal;
static bool restore_terminal;
#endif

static void on_interrupt(int signal_number)
{
    (void)signal_number;
    interrupted = 1;
}

static double now_ms(void)
{
#ifdef _WIN32
    LARGE_INTEGER ticks;
    QueryPerformanceCounter(&ticks);
    return 1000.0 * (double)ticks.QuadPart / (double)clock_frequency.QuadPart;
#else
    struct timespec instant;
    clock_gettime(CLOCK_MONOTONIC, &instant);
    return 1000.0 * (double)instant.tv_sec + 1e-6 * (double)instant.tv_nsec;
#endif
}

static void wait_until(double deadline_ms)
{
    double remaining;
    while (!interrupted && (remaining = deadline_ms - now_ms()) > 0.0) {
#ifdef _WIN32
        if (remaining > 1.5) {
            Sleep((DWORD)(remaining - 0.5));
        } else {
            Sleep(0);
        }
#else
        struct timespec delay = {0, (long)(remaining * 1e6)};
        nanosleep(&delay, NULL);
#endif
    }
}

static int read_key(void)
{
#ifdef _WIN32
    return _kbhit() ? _getch() : -1;
#else
    fd_set input;
    struct timeval timeout = {0};
    unsigned char key;
    FD_ZERO(&input);
    FD_SET(STDIN_FILENO, &input);
    if (select(STDIN_FILENO + 1, &input, NULL, NULL, &timeout) > 0 &&
        read(STDIN_FILENO, &key, 1) == 1) {
        return key;
    }
    return -1;
#endif
}

static bool poll_controls(sim_chassis_t *sim)
{
    const char *line = NULL;
    uint8_t bytes[UDP_MAX_COMMAND + 1U];
    for (int i = 0; i < 4; ++i) {
        const int length = udp_receive(bytes);
        if (length == 0) {
            break;
        }
        if (length == -2) {
            return false;
        }
        if (length < 0 || !sim_enqueue(sim, bytes, (size_t)length)) {
            fputs("REJECT datagram\n", stderr);
            fflush(stderr);
        }
    }
    switch (read_key()) {
    case '1':
        line = "mode=step";
        break;
    case '2':
        line = "mode=square";
        break;
    case '3':
        line = "cmd=0.25,0,0";
        break;
    case ' ':
        line = "mode=stop";
        break;
    case 'r':
        line = "mode=reset";
        break;
    case 'q':
        interrupted = 1;
        break;
    default:
        break;
    }
    if (line != NULL && !sim_enqueue(sim, (const uint8_t *)line, strlen(line))) {
        fputs("REJECT console command\n", stderr);
    }
    return true;
}

static int run_live(vofa_format_t format)
{
    sim_chassis_t sim;
    unsigned long late_periods = 0;
    bool healthy = true;
    if (!sim_init(&sim, true, format) || !udp_open()) {
        fputs("Could not open loopback UDP port 1348.\n", stderr);
        return 1;
    }
#ifdef _WIN32
    QueryPerformanceFrequency(&clock_frequency);
    const bool timer_set = timeBeginPeriod(1) == TIMERR_NOERROR;
#else
    if (isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO, &original_terminal) == 0) {
        struct termios terminal = original_terminal;
        terminal.c_lflag &= (tcflag_t)~(ICANON | ECHO);
        restore_terminal = tcsetattr(STDIN_FILENO, TCSANOW, &terminal) == 0;
    }
#endif
    signal(SIGINT, on_interrupt);
    signal(SIGTERM, on_interrupt);
    puts("UDP TX 127.0.0.1:1347 | RX 127.0.0.1:1348 | calibration 2 s");
    puts("1 step | 2 square | 3 forward | Space ESTOP | r reset | q quit");
    fflush(stdout);
    double deadline = now_ms();
    while (healthy && !interrupted) {
        deadline += 10.0;
        wait_until(deadline);
        healthy = poll_controls(&sim);
        if (healthy && !interrupted) {
            sim_tick(&sim);
        }
        /* 绝对期限避免累积漂移；长暂停后不突发回放过期控制拍。 */
        const double late = now_ms() - deadline;
        if (late >= 10.0) {
            const unsigned long missed = (unsigned long)(late / 10.0);
            late_periods += missed;
            deadline += (double)missed * 10.0;
        }
    }
#ifdef _WIN32
    if (timer_set) {
        timeEndPeriod(1);
    }
#else
    if (restore_terminal) {
        tcsetattr(STDIN_FILENO, TCSANOW, &original_terminal);
    }
#endif
    udp_close();
    printf("Skipped periods: %lu, dropped telemetry: %lu\n", late_periods,
           (unsigned long)sim.app.dropped_frames);
    return healthy ? 0 : 1;
}

int main(int argc, char **argv)
{
    if (argc == 2 && strcmp(argv[1], "--headless") == 0) {
        return run_headless();
    }
    if ((argc == 2 || argc == 4) && strcmp(argv[1], "--live") == 0) {
        if (argc == 2) {
            return run_live(VOFA_JUSTFLOAT);
        }
        if (strcmp(argv[2], "--proto") == 0) {
            if (strcmp(argv[3], "firewater") == 0) {
                return run_live(VOFA_FIREWATER);
            }
            if (strcmp(argv[3], "justfloat") == 0) {
                return run_live(VOFA_JUSTFLOAT);
            }
        }
    }
    fputs("Usage: mecanum_sim --headless | --live [--proto justfloat|firewater]\n",
          stderr);
    return 2;
}
