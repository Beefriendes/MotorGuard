// CR-H6-02 test copy (RPM_JITTER=0 env: constant reported rpm once settled). OBS test copy of the A1 Capture harness: telemetry rpm gets a +/-1.5 rpm deterministic jitter (real encoder never reports a constant value)
// Host test of BoardA_A1_Capture.ino: real sketch + MPU FIFO model + Board B v0.2.0-beta-like mock over MG/1.
#include "Arduino.h"
#include "mg1.hpp"
#include <fstream>
#include <string>
#include <cstdlib>
using namespace a3::mg1;
HardwareSerial Serial, Serial1;
void setup(); void loop();
#include "r4_bridge.h"
static bool jitter_on(){ const char* e=getenv("RPM_JITTER"); return !(e && e[0]=='0'); }
#undef r4b_process
extern "C" int r4b_process(const SensorFrame*, double, R4Input*, R4Engine*, R4EngineResult*);
unsigned n_process = 0;
extern "C" int sim_r4b_process(const SensorFrame* f, double c, R4Input* in, R4Engine* e, R4EngineResult* o) {
    int r = r4b_process(f, c, in, e, o); ++n_process; delay(95); return r;   // ESP32 STATUS2 proc_us_max=95439
}
namespace sim { extern std::vector<int16_t> src; }
struct BoardB {   // states 0 IDLE 1 STARTUP 2 NORMAL 3 WARNING 4 DERATING 5 FAULT
    u32 boot = 0xB0B0B0B0u, seq = 1, run = 0; int st = 0; u32 reason = 0;
    double rpm = 0; u32 t_start = 0, t_hb_rx = 0, t_diag = 0, t_derate = 0, t_last_tel = 0, t_last_hb = 0; bool have_diag = false;
    int high = 0, normal = 0, post_high = 0; std::vector<u8> buf; std::deque<u32> hist; u32 a_boot = 0;
    unsigned accepted = 0, sev_count[4] = {0,0,0,0}, rejected = 0; u32 t_first_450 = 0, t_fault = 0; double rpm_sum450 = 0; unsigned n450 = 0;
    FILE* log; bool mute_tel = false, no_derate = false;
    u16 duty() const { return st == 4 ? 450 : (st >= 1 && st <= 3) ? 600 : 0; }
    void fault(u32 r, u32 now) { if (st != 5) { st = 5; reason |= r; t_fault = now; fprintf(log, "B,FAULT,%u,reason=%u\n", now, r); } }
    void start(u32 now) { if (st == 0 || st == 5) { reason = 0; ++run; st = 1; t_start = now; have_diag = false; high = normal = post_high = 0; fprintf(log, "B,START,%u,run=%u\n", now, run); } }
    void stop(u32 now) { if (st != 0 && st != 5) { st = 0; fprintf(log, "B,STOP,%u\n", now); } }
    void send(const Packet& p) { Frame f = encode(p); for (size_t i = 0; i < f.size; ++i) Serial1.rx.push_back(f.bytes[i]); }
    void on_frame(u32 now) {
        Frame f{}; f.size = buf.size(); if (f.size > 84) { buf.clear(); return; } std::copy(buf.begin(), buf.end(), f.bytes.begin()); buf.clear();
        Packet p{}; if (!decode(f, p)) { ++rejected; return; }
        if (p.type == 1) { a_boot = p.boot; t_hb_rx = now; return; }
        if (p.type != 3) return;
        auto b = p.p.data(); u32 bb = get32(b), rr = get32(b+4), tele = get32(b+12); u8 sev = b[18];
        bool in_hist = false; for (u32 s : hist) in_hist |= s == tele;
        bool running = st >= 1 && st <= 4;
        if (!(running && bb == boot && rr == run && in_hist)) { ++rejected; return; }
        ++accepted; if (sev <= 3) ++sev_count[sev]; t_diag = now; have_diag = true;
        fprintf(log, "B,DIAG,%u,sev=%u,state=%d\n", now, sev, st);
        if (sev == 3) { fault(4, now); return; }
        if (st == 4) { if (now - t_derate >= 1000) { post_high = sev == 2 ? std::min(2, post_high + 1) : 0; if (post_high >= 2) fault(8, now); } return; }
        high = sev == 2 ? std::min(2, high + 1) : 0; normal = sev == 0 ? std::min(2, normal + 1) : 0;
        if (high >= 2 && !no_derate) { st = 4; t_derate = now; post_high = 0; fprintf(log, "B,DERATE,%u\n", now); }
        else if (sev == 1 || sev == 2) st = 3;
        else if (st == 1 && sev == 0) st = 2;
        else if (st == 3 && normal >= 2) st = 2;
    }
    void tick(u32 now) {
        while (!Serial1.tx.empty()) { u8 c = Serial1.tx.front(); Serial1.tx.erase(Serial1.tx.begin()); buf.push_back(c); if (!c) on_frame(now); }
        bool running = st >= 1 && st <= 4;
        if (running) {
            if (now - t_hb_rx > 500) fault(1, now);
            if (!have_diag && now - t_start > 2500) fault(32, now);
            if (have_diag && now - t_diag > 1500) fault(16, now);
            if (now - t_start > 45000) fault(64, now);
        }
        double target = duty() == 600 ? 276.0 : duty() == 450 ? 205.0 : 0.0;
        if (st == 5) target = 0;
        rpm += (target - rpm) * 0.001;                          // ~1 s time constant at 1 ms ticks
        if (st == 4 && now - t_derate > 8000) { rpm_sum450 += rpm; ++n450; if (!t_first_450) t_first_450 = now; }
        while (now - t_last_hb >= 100) { t_last_hb += 100; send(heartbeat(boot, seq++, t_last_hb, 2, 1, run)); }
        while (now - t_last_tel >= 50) { t_last_tel += 50; u32 s = seq++;   // real-time 20 Hz even while Board A is busy
            int ma = duty() ? (duty() == 600 ? 26 : 24) : 0;
            if (!mute_tel) send(telemetry(boot, s, t_last_tel, run, u16(rpm > 1 ? rpm * 10 + (jitter_on() ? int((s * 7) % 31) - 15 : 0) : rpm * 10), 5975, int16_t(ma), duty(), u8(st), 3));
            hist.push_back(s); if (hist.size() > 64) hist.pop_front(); }
    }
};
int main(int argc, char** argv) {
    // args: raw.bin mode(0/6/4) start_s stop_s total_s usb_out.txt
    std::ifstream f(argv[1], std::ios::binary); std::vector<char> b((std::istreambuf_iterator<char>(f)), {});
    sim::src.assign((int16_t*)b.data(), (int16_t*)(b.data() + b.size()));
    char mode = argv[2][0]; double t_on = atof(argv[3]), t_off = atof(argv[4]), total = atof(argv[5]);
    BoardB B; B.log = stderr;
    const double k_stop = getenv("K_STOP") ? atof(getenv("K_STOP")) : 1e9;       // PC keepalive stops (script crash)
    const double tel_t = getenv("TEL_DROP_T") ? atof(getenv("TEL_DROP_T")) : -1, tel_d = getenv("TEL_DROP_D") ? atof(getenv("TEL_DROP_D")) : 0;
    double last_k = 0;
    const double cmd_t = getenv("CMD_T") ? atof(getenv("CMD_T")) : -1; const char cmd_c = getenv("CMD_C") ? getenv("CMD_C")[0] : 0; bool cmd_done = false;
    const double start2 = getenv("START2_T") ? atof(getenv("START2_T")) : -1; bool started2 = false;
    B.no_derate = getenv("NO_DERATE") != nullptr;
    bool was_running = false; u32 end_ms = 0; bool x_sent = false;
    // CMDS="t:c,t:c,..." extra USB commands at given seconds; B_RESET_T: Board B 'r' (FAULT -> IDLE)
    std::vector<std::pair<double,char>> cmds; if (const char* cs = getenv("CMDS")) { std::string t(cs); size_t p = 0;
        while (p < t.size()) { size_t q = t.find(',', p); if (q == std::string::npos) q = t.size(); std::string it = t.substr(p, q - p);
            size_t c = it.find(':'); cmds.push_back({atof(it.substr(0, c).c_str()), it[c + 1]}); p = q + 1; } }
    size_t next_cmd = 0; const double b_reset = getenv("B_RESET_T") ? atof(getenv("B_RESET_T")) : -1; bool b_reset_done = false;
    setup();
    bool cmd_sent = false, started = false, stopped = false;
    while (sim::now_us < (uint64_t)(total * 1e6)) {
        u32 now = millis();
        if (!cmd_sent && now >= 1000) { Serial.rx.push_back(uint8_t(mode)); cmd_sent = true; }
        if (now / 1000.0 < k_stop && now - last_k >= 500) { last_k = now; Serial.rx.push_back('k'); }
        if (cmd_t >= 0 && !cmd_done && now >= cmd_t * 1000) { Serial.rx.push_back(uint8_t(cmd_c)); cmd_done = true; }
        while (next_cmd < cmds.size() && now >= cmds[next_cmd].first * 1000) { Serial.rx.push_back(uint8_t(cmds[next_cmd].second)); ++next_cmd; }
        if (b_reset >= 0 && !b_reset_done && now >= b_reset * 1000) { b_reset_done = true; if (B.st == 5) { B.st = 0; fprintf(stderr, "B,RESET,%u\n", now); } }
        if (start2 >= 0 && !started2 && now >= start2 * 1000) { B.start(now); started2 = true; }
        // like the PC script: when Board B stops or faults, read 1.5 s more, then x (IDLE)
        if (B.st >= 1 && B.st <= 4) was_running = true;
        if (was_running && (B.st == 0 || B.st == 5) && !end_ms) end_ms = now;
        if (end_ms && !x_sent && start2 < 0 && !getenv("NO_AUTO_X") && now >= end_ms + 1500) { Serial.rx.push_back('x'); x_sent = true; }
        if (getenv("X_T") && !x_sent && now >= atof(getenv("X_T")) * 1000) { Serial.rx.push_back('x'); x_sent = true; }   // idle capture end
        B.mute_tel = tel_t >= 0 && now / 1000.0 >= tel_t && now / 1000.0 < tel_t + tel_d;
        if (!started && now >= t_on * 1000) { B.start(now); started = true; }
        if (!stopped && now >= t_off * 1000) { B.stop(now); stopped = true; }
        loop();
        for (int i = 0; i < 4; ++i) { delayMicroseconds(250); B.tick(millis()); }
    }
    FILE* o = fopen(argv[6], "wb"); fwrite(Serial.tx.data(), 1, Serial.tx.size(), o); fclose(o);
    fprintf(stderr, "B,SUMMARY,final_state=%d,reason=%u,accepted=%u,rejected=%u,sev0=%u,sev1=%u,sev2=%u,sev3=%u,derate_ms=%u,fault_ms=%u,rpm450_mean_after8s=%.1f,n450=%u\n",
            B.st, B.reason, B.accepted, B.rejected, B.sev_count[0], B.sev_count[1], B.sev_count[2], B.sev_count[3], B.t_derate, B.t_fault,
            B.n450 ? B.rpm_sum450 / B.n450 : 0.0, B.n450);
}
