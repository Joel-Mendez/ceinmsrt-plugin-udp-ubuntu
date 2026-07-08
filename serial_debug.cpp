// Event-driven consumer test: reader threads push every frame into a
// queue and notify a condition variable; a SEPARATE consumer thread
// (standing in for something like setDofTorque, decoupled from the
// reader) wakes on notification and drains the WHOLE queue each time —
// never just "the newest" — so no frame can ever be skipped no matter
// how the two threads happen to be scheduled relative to each other.
// This replaces the independently-clocked poll (which reproduced the
// stall/catch-up jitter) with wake-on-update + full-drain.
//
// Wire protocol matches the REAL plugin's MuxPacket exactly: 0xAA header +
// 48-byte payload (12 floats) + 0xEE footer = 50 B/frame, confirmed by the
// footer byte (verified against live raw serial bytes 2026-07-08 — an
// earlier version of this file assumed a 49 B/frame, no-footer,
// header-repetition scheme that doesn't match the current Arduino firmware
// at all, so it silently produced zero confirmed frames). The architecture
// (event-driven, full-drain) doesn't depend on frame format, only on never
// discarding a confirmed frame.
#include <iostream>
#include <fstream>
#include <iomanip>
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <stdint.h>

struct Row
{
    const char* side;
    float time, pos, vel, echo;
};

std::mutex qMutex;
std::condition_variable qCv;
std::deque<Row> queue_;

// Second stage queue: the first consumer forwards every row it drains
// into this queue instead of a point-samplable atomic, so the downstream
// consumer also wakes on update and drains everything, rather than
// polling on its own fixed clock.
std::mutex q2Mutex;
std::condition_variable q2Cv;
std::deque<Row> queue2_;

int openSerial(const char* port)
{
    int fd = open(port, O_RDWR | O_NOCTTY);
    if (fd < 0)
    {
        perror(port);
        exit(1);
    }

    termios tty{};
    tcgetattr(fd, &tty);

    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;

    // Crucial: Disable DTR toggle on open/close to prevent Arduino reset
    tty.c_cflag &= ~HUPCL;

    tty.c_iflag = 0;
    tty.c_oflag = 0;
    tty.c_lflag = 0;

    tcsetattr(fd, TCSANOW, &tty);
    return fd;
}

// Continuous blocking read, one frame at a time — the proven-clean
// producer pattern. On each frame, push it to the shared queue and
// notify the consumer. Never touches the CSV itself.
//
// Real protocol (verified against live raw bytes 2026-07-08): 0xAA header +
// 48-byte payload (12 floats) + 0xEE footer = 50 B/frame. A frame at offset
// 0 is only accepted once the byte at offset PKT+1 (49) — the footer — is
// 0xEE. This is the CURRENT Arduino firmware's format; an earlier version
// of this file assumed a 49-byte, no-footer, header-repetition scheme,
// which silently matched zero frames against the real hardware (byte 49 is
// 0xEE, never 0xAA, so the old check always failed). On a mismatch, drop a
// single byte and keep hunting, rather than flushing the whole input queue.
void runArduino(int fd, const char* side)
{
    constexpr int PKT   = 48;      // 12 floats
    constexpr int FRAME = PKT + 2; // header + payload + footer

    uint8_t buf[4096];
    int head = 0;

    while (true)
    {
        while (head < FRAME)
        {
            int n = read(fd, buf + head, sizeof(buf) - head);
            if (n > 0) head += n;
        }

        if (buf[0] == 0xAA && buf[PKT + 1] == 0xEE)
        {
            float hip_pos, hip_vel, time, echo;
            memcpy(&hip_pos, buf + 1,      4);  // float #0
            memcpy(&hip_vel, buf + 1 + 4,  4);  // float #1
            memcpy(&time,    buf + 1 + 8,  4);  // float #2
            memcpy(&echo,    buf + 1 + 44, 4);  // float #11 (last field)

            memmove(buf, buf + FRAME, head - FRAME); // drop the confirmed frame
            head -= FRAME;

            {
                std::lock_guard<std::mutex> lock(qMutex);
                queue_.push_back(Row{side, time, hip_pos, hip_vel, echo});
            }
            qCv.notify_one();
        }
        else
        {
            memmove(buf, buf + 1, head - 1); // drop one byte, resync
            head -= 1;
        }
    }
}

// Second stage: same notify+drain pattern as the first consumer, applied
// one layer downstream. Wakes when the first consumer forwards rows,
// drains the WHOLE queue each time — no fixed clock, nothing point-sampled.
void downstreamConsumer()
{
    std::ofstream csv("serial_debug_downstream_poll_log.csv");
    csv << std::fixed << std::setprecision(4);
    csv << "side,arduino_time,dt,pos,vel\n";

    float lastTimeRight = 0, lastTimeLeft = 0;

    while (true)
    {
        std::deque<Row> drained;
        {
            std::unique_lock<std::mutex> lock(q2Mutex);
            q2Cv.wait(lock, [] { return !queue2_.empty(); });
            drained.swap(queue2_);
        }

        for (const Row& r : drained)
        {
            float& lastTime = (r.side[0] == 'r') ? lastTimeRight : lastTimeLeft;
            float dt = r.time - lastTime;
            lastTime = r.time;

            csv << r.side << ',' << r.time << ',' << dt << ',' << r.pos << ',' << r.vel << std::endl;
        }
    }
}

int main()
{
    std::ofstream csv("serial_debug_eventdriven_log.csv");
    csv << std::fixed << std::setprecision(4);
    csv << "side,arduino_time,dt,pos,vel\n";

    int fdRight = openSerial("/dev/serial/by-id/usb-Arduino_LLC_Arduino_MKR_WiFi_1010_84E6EF3E5030574B412E3120FF17261A-if00");
    int fdLeft  = openSerial("/dev/serial/by-id/usb-Arduino_LLC_Arduino_MKR_WiFi_1010_031C7B5550305733502E3120FF0B210F-if00");

    std::thread tRight(runArduino, fdRight, "right");
    std::thread tLeft (runArduino, fdLeft,  "left");
    tRight.detach();
    tLeft.detach();

    std::thread tDownstream(downstreamConsumer);
    tDownstream.detach();

    float lastTimeRight = 0, lastTimeLeft = 0;

    while (true)
    {
        std::deque<Row> drained;
        {
            std::unique_lock<std::mutex> lock(qMutex);
            qCv.wait(lock, [] { return !queue_.empty(); });
            drained.swap(queue_); // grab everything that's arrived, not just the newest
        }

        for (const Row& r : drained)
        {
            float& lastTime = (r.side[0] == 'r') ? lastTimeRight : lastTimeLeft;
            float dt = r.time - lastTime;
            lastTime = r.time;

            csv << r.side << ',' << r.time << ',' << dt << ',' << r.pos << ',' << r.vel << std::endl;

            {
                std::lock_guard<std::mutex> lock(q2Mutex);
                queue2_.push_back(r);
            }
            q2Cv.notify_one();
        }
    }

    return 0;
}
