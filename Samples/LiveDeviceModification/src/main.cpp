#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include "openvr.h"
#include "DeviceStateCommandSender.h"
#include "IDeviceStateEventReceiver.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>
#include <cctype>

#pragma comment(lib, "ws2_32.lib")

static const double HMD_POS_MAX_METERS = 0.3;
static const double HMD_ROT_MAX_DEGREES = 120.0;
static const double CTRL_RADIUS_MIN_METERS = 0.25;
static const double CTRL_RADIUS_MAX_METERS = 0.8;
static const double CTRL_VERTICAL_SCALE = 0.7;
static const double CTRL_ROT_MAX_DEGREES = 180.0;
static const double JITTER_SEC = 0.05;
static const double MIN_SEND_INTERVAL_SEC = 0.008;
static const double BLEND_SEC = 0.25;
static const double PI = 3.14159265358979;

using Clock = std::chrono::steady_clock;

static Clock::duration secs(double s) {
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
}
static double since(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double>(b - a).count();
}

// ---------- quaternion helpers ----------
struct Q { double w = 1, x = 0, y = 0, z = 0; };

static Q qmul(const Q& a, const Q& b) {
    Q r;
    r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return r;
}
static Q qconj(const Q& a) { Q r; r.w = a.w; r.x = -a.x; r.y = -a.y; r.z = -a.z; return r; }
static Q qnorm(Q a) {
    double n = std::sqrt(a.w * a.w + a.x * a.x + a.y * a.y + a.z * a.z);
    if (n < 1e-12) return Q();
    a.w /= n; a.x /= n; a.y /= n; a.z /= n;
    return a;
}
static Q qaxis(int axis, double deg) {
    double h = deg * PI / 360.0, s = std::sin(h);
    Q q; q.w = std::cos(h);
    if (axis == 0) q.x = s; else if (axis == 1) q.y = s; else q.z = s;
    return q;
}
static void qrot(const Q& q, const double v[3], double o[3]) {
    double tx = 2 * (q.y * v[2] - q.z * v[1]);
    double ty = 2 * (q.z * v[0] - q.x * v[2]);
    double tz = 2 * (q.x * v[1] - q.y * v[0]);
    o[0] = v[0] + q.w * tx + (q.y * tz - q.z * ty);
    o[1] = v[1] + q.w * ty + (q.z * tx - q.x * tz);
    o[2] = v[2] + q.w * tz + (q.x * ty - q.y * tx);
}
static Q slerp(Q a, Q b, double t) {
    double d = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
    if (d < 0) { b.w = -b.w; b.x = -b.x; b.y = -b.y; b.z = -b.z; d = -d; }
    if (d > 0.9995) {
        Q r; r.w = a.w + (b.w - a.w) * t; r.x = a.x + (b.x - a.x) * t;
        r.y = a.y + (b.y - a.y) * t; r.z = a.z + (b.z - a.z) * t;
        return qnorm(r);
    }
    double th = std::acos(d), s = std::sin(th);
    double wa = std::sin((1 - t) * th) / s, wb = std::sin(t * th) / s;
    Q r; r.w = a.w * wa + b.w * wb; r.x = a.x * wa + b.x * wb;
    r.y = a.y * wa + b.y * wb; r.z = a.z * wa + b.z * wb;
    return r;
}

// ---------- BVH animation ----------
struct Pose { double p[3] = {0, 0, 0}; Q q; };

struct Anim {
    std::string name;
    double dt = 1.0 / 30.0;
    double duration = 0;
    std::vector<Pose> head, left, right;

    Pose sample(int role, double t, bool loop) const {
        const std::vector<Pose>& tr = role == 0 ? head : (role == 1 ? left : right);
        int n = (int)tr.size();
        if (n == 1) return tr[0];
        double f = t / dt;
        int i = (int)std::floor(f);
        double fr = f - i;
        if (i < 0) { i = 0; fr = 0; }
        int i1 = i + 1;
        if (loop) { i %= n; i1 %= n; }
        else if (i >= n - 1) return tr[n - 1];
        const Pose& a = tr[i]; const Pose& b = tr[i1];
        Pose o;
        for (int k = 0; k < 3; k++) o.p[k] = a.p[k] + (b.p[k] - a.p[k]) * fr;
        o.q = slerp(a.q, b.q, fr);
        return o;
    }
};

struct Joint {
    std::string name;
    int parent = -1;
    double off[3] = {0, 0, 0};
    std::vector<int> ch;  // 0-2 pos XYZ, 3-5 rot XYZ
    int ch0 = 0;
};

static bool readJoint(std::istream& in, std::vector<Joint>& js, int parent,
                      const std::string& name, int& chanCount) {
    std::string tok;
    in >> tok;
    if (tok != "{") return false;
    int me = (int)js.size();
    js.push_back(Joint());
    js[me].name = name;
    js[me].parent = parent;
    js[me].ch0 = chanCount;
    while (in >> tok) {
        if (tok == "OFFSET") {
            in >> js[me].off[0] >> js[me].off[1] >> js[me].off[2];
        } else if (tok == "CHANNELS") {
            int n; in >> n;
            for (int i = 0; i < n; i++) {
                std::string c; in >> c;
                int code = -1;
                if (c == "Xposition") code = 0; else if (c == "Yposition") code = 1;
                else if (c == "Zposition") code = 2; else if (c == "Xrotation") code = 3;
                else if (c == "Yrotation") code = 4; else if (c == "Zrotation") code = 5;
                js[me].ch.push_back(code);
            }
            chanCount += n;
        } else if (tok == "JOINT") {
            std::string nm; in >> nm;
            if (!readJoint(in, js, me, nm, chanCount)) return false;
        } else if (tok == "End") {
            std::string s; in >> s >> s;
            while (in >> s && s != "}") {}
        } else if (tok == "}") {
            return true;
        }
    }
    return false;
}

static std::string normName(std::string s) {
    std::string o;
    for (char c : s) if (std::isalnum((unsigned char)c)) o += (char)std::tolower((unsigned char)c);
    size_t p = o.find("mixamorig");
    if (p == 0) o = o.substr(9);
    return o;
}

static int findJoint(const std::vector<Joint>& js, const std::vector<std::string>& cands) {
    for (size_t i = 0; i < js.size(); i++) {
        std::string n = normName(js[i].name);
        for (auto& c : cands) if (n == c) return (int)i;
    }
    return -1;
}

static std::shared_ptr<Anim> loadBvh(const std::filesystem::path& path, double userScale, std::string& err) {
    std::ifstream in(path);
    if (!in) { err = "cannot open"; return nullptr; }
    std::string tok, name;
    in >> tok;
    if (tok != "HIERARCHY") { err = "no HIERARCHY"; return nullptr; }
    in >> tok >> name;  // ROOT <name>
    std::vector<Joint> js;
    int chanCount = 0;
    if (!readJoint(in, js, -1, name, chanCount)) { err = "bad hierarchy"; return nullptr; }
    in >> tok;
    if (tok != "MOTION") { err = "no MOTION"; return nullptr; }
    int frames = 0; double dt = 0.0333;
    in >> tok >> frames;      // Frames: N
    in >> tok >> tok >> dt;   // Frame Time: X
    if (frames < 1 || chanCount < 1) { err = "empty motion"; return nullptr; }
    std::vector<double> data((size_t)frames * chanCount);
    for (auto& d : data) if (!(in >> d)) { err = "truncated data"; return nullptr; }

    int hi = findJoint(js, {"head"});
    int li = findJoint(js, {"lefthand", "lhand", "handl", "leftwrist", "lwrist"});
    int ri = findJoint(js, {"righthand", "rhand", "handr", "rightwrist", "rwrist"});
    if (hi < 0 || li < 0 || ri < 0) {
        err = "need Head/LeftHand/RightHand joints; found:";
        for (auto& j : js) err += " " + j.name;
        return nullptr;
    }

    auto fk = [&](int f, std::vector<Pose>& g) {
        g.assign(js.size(), Pose());
        const double* row = &data[(size_t)f * chanCount];
        for (size_t j = 0; j < js.size(); j++) {
            double lp[3] = {js[j].off[0], js[j].off[1], js[j].off[2]};
            Q lq;
            for (size_t k = 0; k < js[j].ch.size(); k++) {
                double v = row[js[j].ch0 + k];
                int c = js[j].ch[k];
                if (c >= 0 && c <= 2) lp[c] += v;
                else if (c >= 3) lq = qmul(lq, qaxis(c - 3, v));
            }
            if (js[j].parent < 0) {
                for (int i = 0; i < 3; i++) g[j].p[i] = lp[i];
                g[j].q = lq;
            } else {
                const Pose& P = g[js[j].parent];
                double r[3];
                qrot(P.q, lp, r);
                for (int i = 0; i < 3; i++) g[j].p[i] = P.p[i] + r[i];
                g[j].q = qnorm(qmul(P.q, lq));
            }
        }
    };

    std::vector<Pose> g0;
    fk(0, g0);
    double minY = 1e9;
    for (auto& p : g0) minY = std::min(minY, p.p[1]);
    double h = g0[hi].p[1] - minY;
    double scale = (h > 5.0 ? 0.01 : 1.0) * userScale;

    auto a = std::make_shared<Anim>();
    a->name = path.stem().string();
    a->dt = dt > 0 ? dt : 0.0333;
    a->duration = frames * a->dt;
    a->head.resize(frames); a->left.resize(frames); a->right.resize(frames);

    for (int f = 0; f < frames; f++) {
        std::vector<Pose> g;
        fk(f, g);
        for (int i = 0; i < 3; i++) {
            a->head[f].p[i] = (g[hi].p[i] - g0[hi].p[i]) * scale;
            a->left[f].p[i] = (g[li].p[i] - g[hi].p[i]) * scale;
            a->right[f].p[i] = (g[ri].p[i] - g[hi].p[i]) * scale;
        }
        a->head[f].q = qnorm(qmul(g[hi].q, qconj(g0[hi].q)));
        a->left[f].q = qnorm(qmul(g[li].q, qconj(g0[li].q)));
        a->right[f].q = qnorm(qmul(g[ri].q, qconj(g0[ri].q)));
    }
    return a;
}

// ---------- receiver ----------
class GlitchReceiver : public IDeviceStateEventReceiver {
public:
    GlitchReceiver(DeviceStateCommandSender& s, std::string dir, double yawOffset, double scale)
        : sender(s), rng(std::random_device{}()), emoteDir(std::move(dir)),
          animYawOffset(yawOffset), userScale(scale) { reload(); }

    std::atomic<bool> enabled{false};

    void reload() {
        std::lock_guard<std::mutex> lk(mtx);
        anims.clear();
        std::error_code ec;
        if (!std::filesystem::exists(emoteDir, ec)) {
            std::cout << "Emote folder not found: " << emoteDir << "\n";
            return;
        }
        for (auto& e : std::filesystem::directory_iterator(emoteDir, ec)) {
            if (!e.is_regular_file()) continue;
            auto ext = e.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
            if (ext != ".bvh") continue;
            std::string err;
            auto a = loadBvh(e.path(), userScale, err);
            if (!a) { std::cout << "Skipped " << e.path().filename().string() << ": " << err << "\n"; continue; }
            std::string key = a->name;
            std::transform(key.begin(), key.end(), key.begin(), ::tolower);
            anims[key] = a;
            std::cout << "Loaded " << key << " (" << a->duration << "s)\n";
        }
    }

    void handleCommand(const std::string& line) {
        std::istringstream ss(line);
        std::string cmd, arg;
        ss >> cmd;
        std::getline(ss, arg);
        while (!arg.empty() && (arg[0] == ' ' || arg[0] == '\t')) arg.erase(0, 1);
        while (!arg.empty() && (arg.back() == '\r' || arg.back() == '\n' || arg.back() == ' ')) arg.pop_back();
        std::transform(cmd.begin(), cmd.end(), cmd.begin(), ::tolower);
        std::transform(arg.begin(), arg.end(), arg.begin(), ::tolower);

        if (cmd == "reload") { reload(); return; }
        if (cmd == "list") {
            std::lock_guard<std::mutex> lk(mtx);
            std::cout << "Emotes:";
            for (auto& kv : anims) std::cout << " " << kv.first;
            std::cout << " glitch\n";
            return;
        }
        if (cmd == "stop") {
            std::lock_guard<std::mutex> lk(mtx);
            if (enabled && !play.stopping) { play.stopping = true; play.stopAt = Clock::now(); }
            return;
        }
        if (cmd == "glitch") { startPlay(nullptr, true, true); return; }
        if (cmd == "play" || cmd == "loop") {
            std::shared_ptr<Anim> a;
            {
                std::lock_guard<std::mutex> lk(mtx);
                auto it = anims.find(arg);
                if (it == anims.end())
                    for (auto jt = anims.begin(); jt != anims.end(); ++jt)
                        if (jt->first.find(arg) != std::string::npos) { it = jt; break; }
                if (it != anims.end()) a = it->second;
            }
            if (!a) { std::cout << "No emote matching '" << arg << "'\n"; return; }
            startPlay(a, false, cmd == "loop");
            std::cout << "Playing " << a->name << (cmd == "loop" ? " (loop)" : "") << "\n";
        }
    }

    void DevicePoseChanged(uint32_t idx, DevicePose oldPose, DevicePose newPose) override {
        if (!enabled.load()) {
            headValid = false;
            auto it = states.find(idx);
            if (it != states.end() && it->second.overridden) {
                sender.setUseOverriddenDevicePose(idx, false);
                it->second.overridden = false;
                it->second.hasSent = false;
            }
            return;
        }
        vr::IVRSystem* sys = vr::VRSystem();
        if (!sys) return;
        auto cls = sys->GetTrackedDeviceClass(idx);
        bool isHmd = (cls == vr::TrackedDeviceClass_HMD);
        bool isCtrl = (cls == vr::TrackedDeviceClass_Controller);
        if (!isHmd && !isCtrl) return;
        if (!newPose.poseIsValid) return;

        int role = 0;
        if (isCtrl) {
            auto r = sys->GetControllerRoleForTrackedDeviceIndex(idx);
            if (r == vr::TrackedControllerRole_LeftHand) role = 1;
            else if (r == vr::TrackedControllerRole_RightHand) role = 2;
            else return;
        }

        DevicePose base = newPose;
        auto nat = sender.getNaturalDevicePose(idx);
        if (nat.has_value()) base = *nat;

        auto now = Clock::now();
        State& st = states[idx];
        st.controller = isCtrl;
        DevicePose out = base;

        {
            std::lock_guard<std::mutex> lk(mtx);
            if (play.glitch) {
                update(st, now);
                if (isCtrl && headValid) {
                    for (int i = 0; i < 3; i++) out.vecPosition[i] = headPos[i] + st.dp[i];
                } else {
                    for (int i = 0; i < 3; i++) out.vecPosition[i] += st.dp[i];
                }
                out.qRotation = fromQ(qmul(toQ(st.dq), toQ(base.qRotation)));
            } else {
                if (!play.anim) { enabled = false; return; }
                double el = since(play.start, now);
                double dur = play.anim->duration;
                double w = std::min(1.0, el / BLEND_SEC);
                if (!play.loop) {
                    if (el >= dur) { enabled = false; return; }
                    w = std::min(w, (dur - el) / BLEND_SEC);
                }
                if (play.stopping) {
                    w = std::min(w, 1.0 - since(play.stopAt, now) / BLEND_SEC);
                }
                if (w <= 0) { enabled = false; return; }
                w = std::max(0.0, std::min(1.0, w));

                Q bq = toQ(base.qRotation);
                if (isHmd && !play.yawSet) {
                    double fwd[3] = {0, 0, -1}, f[3];
                    qrot(bq, fwd, f);
                    play.yawDeg = std::atan2(-f[0], -f[2]) * 180.0 / PI;
                    play.yawSet = true;
                }
                if (!play.yawSet) return;

                double t = play.loop ? std::fmod(el, dur) : el;
                Pose s = play.anim->sample(role, t, play.loop);
                Q Ry = qaxis(1, animYawOffset + play.yawDeg);
                double d[3];
                qrot(Ry, s.p, d);
                Q dq = qnorm(qmul(qmul(Ry, s.q), qconj(Ry)));

                if (isHmd) {
                    for (int i = 0; i < 3; i++) out.vecPosition[i] = base.vecPosition[i] + d[i] * w;
                    out.qRotation = fromQ(qmul(slerp(Q(), dq, w), bq));
                } else {
                    for (int i = 0; i < 3; i++) {
                        double anchor = headValid ? headPos[i] : base.vecPosition[i];
                        double target = anchor + d[i];
                        out.vecPosition[i] = base.vecPosition[i] + (target - base.vecPosition[i]) * w;
                    }
                    out.qRotation = fromQ(slerp(bq, qmul(dq, bq), w));
                }
            }
        }

        if (isHmd) {
            for (int i = 0; i < 3; i++) headPos[i] = out.vecPosition[i];
            headValid = true;
        }

        if (st.hasSent) {
            if (now - st.lastSend < secs(MIN_SEND_INTERVAL_SEC)) return;
            if (samePose(out, st.lastOut)) return;
        }

        sender.setOverriddenDevicePose(idx, out);
        st.lastOut = out;
        st.lastSend = now;
        st.hasSent = true;
        if (!st.overridden) {
            sender.setUseOverriddenDevicePose(idx, true);
            st.overridden = true;
        }
    }

    void DeviceInputBooleanAdded(uint32_t, const std::string&) override {}
    void DeviceInputBooleanRemoved(uint32_t, const std::string&) override {}
    void DeviceInputScalarAdded(uint32_t, const std::string&) override {}
    void DeviceInputScalarRemoved(uint32_t, const std::string&) override {}
    void DeviceInputSkeletonAdded(uint32_t, const std::string&) override {}
    void DeviceInputSkeletonRemoved(uint32_t, const std::string&) override {}
    void DeviceInputPoseAdded(uint32_t, const std::string&) override {}
    void DeviceInputPoseRemoved(uint32_t, const std::string&) override {}
    void DeviceInputEyeTrackingAdded(uint32_t, const std::string&) override {}
    void DeviceInputEyeTrackingRemoved(uint32_t, const std::string&) override {}
    void DeviceInputBooleanChanged(uint32_t, std::string, BooleanInput, BooleanInput) override {}
    void DeviceInputScalarChanged(uint32_t, std::string, ScalarInput, ScalarInput) override {}
    void DeviceInputSkeletonChanged(uint32_t, std::string, SkeletonInput, SkeletonInput) override {}
    void DeviceInputPoseChanged(uint32_t, std::string, PoseInput, PoseInput) override {}
    void DeviceInputEyeTrackingChanged(uint32_t, std::string, EyeTrackingInput, EyeTrackingInput) override {}

private:
    struct State {
        bool overridden = false;
        bool hasSent = false;
        bool controller = false;
        bool seeded = false;
        Clock::time_point nextJitter{};
        Clock::time_point lastSend{};
        double dp[3] = {0, 0, 0};
        DeviceQuaternion dq;
        DevicePose lastOut;
    };

    struct Playback {
        std::shared_ptr<Anim> anim;
        bool glitch = false;
        bool loop = false;
        bool stopping = false;
        bool yawSet = false;
        double yawDeg = 0;
        Clock::time_point start{};
        Clock::time_point stopAt{};
    };

    DeviceStateCommandSender& sender;
    std::mt19937 rng;
    std::unordered_map<uint32_t, State> states;
    double headPos[3] = {0, 0, 0};
    bool headValid = false;

    std::mutex mtx;
    std::map<std::string, std::shared_ptr<Anim>> anims;
    Playback play;
    std::string emoteDir;
    double animYawOffset;
    double userScale;

    void startPlay(std::shared_ptr<Anim> a, bool glitch, bool loop) {
        std::lock_guard<std::mutex> lk(mtx);
        play = Playback();
        play.anim = a;
        play.glitch = glitch;
        play.loop = loop;
        play.start = Clock::now();
        enabled = true;
        if (glitch) std::cout << "Glitch mode ON (send 'stop' to end)\n";
    }

    static Q toQ(const DeviceQuaternion& d) { Q q; q.w = d.w; q.x = d.x; q.y = d.y; q.z = d.z; return q; }
    static DeviceQuaternion fromQ(const Q& q) { DeviceQuaternion d; d.w = q.w; d.x = q.x; d.y = q.y; d.z = q.z; return d; }

    double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }

    static bool samePose(const DevicePose& a, const DevicePose& b) {
        return a.vecPosition[0] == b.vecPosition[0] && a.vecPosition[1] == b.vecPosition[1] &&
               a.vecPosition[2] == b.vecPosition[2] && a.qRotation.w == b.qRotation.w &&
               a.qRotation.x == b.qRotation.x && a.qRotation.y == b.qRotation.y &&
               a.qRotation.z == b.qRotation.z;
    }

    void randomUnit(double& x, double& y, double& z) {
        double len = 0;
        do {
            x = uni(-1, 1); y = uni(-1, 1); z = uni(-1, 1);
            len = std::sqrt(x * x + y * y + z * z);
        } while (len < 0.05 || len > 1.0);
        x /= len; y /= len; z /= len;
    }

    void randomize(State& st) {
        if (st.controller) {
            double x, y, z;
            randomUnit(x, y, z);
            y *= CTRL_VERTICAL_SCALE;
            double r = uni(CTRL_RADIUS_MIN_METERS, CTRL_RADIUS_MAX_METERS);
            st.dp[0] = x * r; st.dp[1] = y * r; st.dp[2] = z * r;
        } else {
            for (int i = 0; i < 3; i++) st.dp[i] = uni(-HMD_POS_MAX_METERS, HMD_POS_MAX_METERS);
        }
        double ax, ay, az;
        randomUnit(ax, ay, az);
        double maxDeg = st.controller ? CTRL_ROT_MAX_DEGREES : HMD_ROT_MAX_DEGREES;
        double ang = uni(-maxDeg, maxDeg) * PI / 180.0;
        double s = std::sin(ang / 2.0);
        st.dq.w = std::cos(ang / 2.0);
        st.dq.x = ax * s;
        st.dq.y = ay * s;
        st.dq.z = az * s;
    }

    void update(State& st, Clock::time_point now) {
        if (!st.seeded || now >= st.nextJitter) {
            st.seeded = true;
            randomize(st);
            st.nextJitter = now + secs(JITTER_SEC);
        }
    }
};

static GlitchReceiver* g_receiver = nullptr;

static BOOL WINAPI onConsole(DWORD) {
    if (g_receiver) {
        g_receiver->enabled = false;
        Sleep(700);
    }
    return FALSE;
}

static void commandListener(int port) {
    WSADATA wsa;
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) { std::cout << "WSAStartup failed\n"; return; }
    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons((u_short)port);
    inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    if (bind(s, (sockaddr*)&addr, sizeof(addr)) != 0) {
        std::cout << "Could not bind UDP port " << port << "\n";
        return;
    }
    char buf[512];
    while (true) {
        int n = recv(s, buf, sizeof(buf) - 1, 0);
        if (n <= 0) continue;
        buf[n] = 0;
        if (g_receiver) g_receiver->handleCommand(buf);
    }
}

int main(int argc, char** argv) {
    std::string emoteDir = (argc > 1) ? argv[1] : "D:\\conduit\\emotes";
    int port = (argc > 2) ? std::atoi(argv[2]) : 9101;
    double yawOffset = (argc > 3) ? std::atof(argv[3]) : 180.0;  // BVH +Z forward -> SteamVR -Z forward
    double scale = (argc > 4) ? std::atof(argv[4]) : 1.0;
    SetConsoleCtrlHandler(onConsole, TRUE);

    vr::IVRSystem* sys = nullptr;
    while (!sys) {
        vr::EVRInitError err = vr::VRInitError_None;
        sys = vr::VR_Init(&err, vr::VRApplication_Background);
        if (err != vr::VRInitError_None) {
            sys = nullptr;
            std::cout << "Waiting for SteamVR: " << vr::VR_GetVRInitErrorAsEnglishDescription(err) << "\n";
            std::this_thread::sleep_for(std::chrono::seconds(2));
        }
    }

    DeviceStateCommandSender sender;
    int code = sender.initialize();
    if (code != 0) {
        std::cout << "Conduit init failed with code " << code << " (1 = driver not loaded)\n";
        std::this_thread::sleep_for(std::chrono::seconds(15));
        return 1;
    }

    GlitchReceiver receiver(sender, emoteDir, yawOffset, scale);
    g_receiver = &receiver;
    sender.addEventListener(receiver);

    std::thread(commandListener, port).detach();
    std::cout << "Ready. Emotes from " << emoteDir << ", commands on UDP 127.0.0.1:" << port
              << " (play/loop <name>, stop, list, reload, glitch)\n";

    while (true) {
        vr::VREvent_t ev;
        while (sys->PollNextEvent(&ev, sizeof(ev))) {
            if (ev.eventType == vr::VREvent_Quit) {
                receiver.enabled = false;
                std::this_thread::sleep_for(std::chrono::milliseconds(500));
                vr::VR_Shutdown();
                return 0;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
}
