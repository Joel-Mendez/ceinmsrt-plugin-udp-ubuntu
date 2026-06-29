// Compile: g++ -o serial_debug serial_debug.cpp
// Run:     ./serial_debug [left_dev] [right_dev]

#include <cstdio>
#include <cstdint>
#include <time.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>

int open_serial(const char* dev) {
    int fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { perror(dev); return -1; }
    struct termios tty {};
    tcgetattr(fd, &tty);
    cfmakeraw(&tty);
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN]  = 0;
    tty.c_cc[VTIME] = 0;
    tcsetattr(fd, TCSANOW, &tty);
    tcflush(fd, TCIOFLUSH);
    return fd;
}

struct Packet {
    float echo;
    float clock;
};

// Matches ExoPlugin read_latest: drain full buffer, find last 0xAA header.
// Packet format: [0xAA, float(echo), 12 bytes, float(clock)] = 21 bytes
bool read_latest(int fd, Packet& pkt) {
    uint8_t scratch[4096];
    ssize_t total = 0, n;
    while ((n = read(fd, scratch + total, sizeof(scratch) - total)) > 0)
        total += n;

    if (total == 0) return false;

    bool found = false;
    for (int i = 0; i <= (int)total - 20; i++) {
        if (scratch[i] == 0xAA) {
            memcpy(&pkt.echo,  scratch + i + 1,  4);
            memcpy(&pkt.clock, scratch + i + 17, 4);
            found = true;
        }
    }
    return found;
}

int main(int argc, char* argv[]) {
    const char* dev_l  = argc > 1 ? argv[1] : "/dev/ttyACM0";
    const char* dev_r  = argc > 2 ? argv[2] : "/dev/ttyACM1";
    const char* csv_path = argc > 3 ? argv[3] : "serial_debug.csv";

    int fd_l = open_serial(dev_l);
    int fd_r = open_serial(dev_r);
    if (fd_l < 0 || fd_r < 0) return 1;

    FILE* csv = fopen(csv_path, "w");
    if (!csv) { perror(csv_path); return 1; }
    fprintf(csv, "t_jetson,sess_l,sess_r,lag_l,lag_r,dt_l,dt_r\n");

    printf("Left: %s   Right: %s   CSV: %s\n", dev_l, dev_r, csv_path);

    struct timespec t_next, t_now, t_start;
    clock_gettime(CLOCK_MONOTONIC, &t_next);
    t_start = t_next;

    int count = 0;

    float clock_start_l = -1.f, clock_start_r = -1.f;
    float clock_prev_l  = -1.f, clock_prev_r  = -1.f;
    double prev_session_t = -1.0;

    while (true) {
        t_next.tv_nsec += 20000000; // 50 Hz
        if (t_next.tv_nsec >= 1000000000) {
            t_next.tv_nsec -= 1000000000;
            t_next.tv_sec++;
        }
        clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t_next, nullptr);

        clock_gettime(CLOCK_MONOTONIC, &t_now);
        double session_t = (t_now.tv_sec  - t_start.tv_sec) +
                           (t_now.tv_nsec - t_start.tv_nsec) * 1e-9;

        float tx_val = (float)count;
        uint8_t tx[5] = { 0xBB };
        memcpy(&tx[1], &tx_val, 4);
        write(fd_l, tx, 5);
        write(fd_r, tx, 5);

        Packet pkt_l{}, pkt_r{};
        bool ok_l = read_latest(fd_l, pkt_l);
        bool ok_r = read_latest(fd_r, pkt_r);

        float prev_l = clock_prev_l;
        float prev_r = clock_prev_r;

        if (ok_l) {
            if (clock_start_l < 0.f) clock_start_l = pkt_l.clock;
            clock_prev_l = pkt_l.clock;
        }
        if (ok_r) {
            if (clock_start_r < 0.f) clock_start_r = pkt_r.clock;
            clock_prev_r = pkt_r.clock;
        }

        {
            float sess_l = (clock_start_l >= 0.f) ? pkt_l.clock - clock_start_l : -1.f;
            float sess_r = (clock_start_r >= 0.f) ? pkt_r.clock - clock_start_r : -1.f;
            float lag_l  = (sess_l >= 0.f) ? (float)session_t - sess_l : -1.f;
            float lag_r  = (sess_r >= 0.f) ? (float)session_t - sess_r : -1.f;
            float dt_l_v = (ok_l && prev_l >= 0.f) ? pkt_l.clock - prev_l : -1.f;
            float dt_r_v = (ok_r && prev_r >= 0.f) ? pkt_r.clock - prev_r : -1.f;

            char s_sl[16], s_sr[16], s_ll[16], s_lr[16], s_dl[16], s_dr[16];
            sess_l >= 0.f ? snprintf(s_sl, sizeof(s_sl), "%.3f", sess_l)  : snprintf(s_sl, sizeof(s_sl), "---");
            sess_r >= 0.f ? snprintf(s_sr, sizeof(s_sr), "%.3f", sess_r)  : snprintf(s_sr, sizeof(s_sr), "---");
            lag_l  >= 0.f ? snprintf(s_ll, sizeof(s_ll), "%.4f", lag_l)   : snprintf(s_ll, sizeof(s_ll), "---");
            lag_r  >= 0.f ? snprintf(s_lr, sizeof(s_lr), "%.4f", lag_r)   : snprintf(s_lr, sizeof(s_lr), "---");
            dt_l_v >= 0.f ? snprintf(s_dl, sizeof(s_dl), "%.2f", dt_l_v) : snprintf(s_dl, sizeof(s_dl), "---");
            dt_r_v >= 0.f ? snprintf(s_dr, sizeof(s_dr), "%.2f", dt_r_v) : snprintf(s_dr, sizeof(s_dr), "---");

            printf("J=%.3f  L=%-8s R=%-8s  |  lag_L=%-8s lag_R=%-8s  |  dt_L=%s  dt_R=%s\n",
                   session_t, s_sl, s_sr, s_ll, s_lr, s_dl, s_dr);

            fprintf(csv, "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                    session_t, sess_l, sess_r, lag_l, lag_r, dt_l_v, dt_r_v);
            fflush(stdout);
            fflush(csv);
        }

        count++;
    }
}
