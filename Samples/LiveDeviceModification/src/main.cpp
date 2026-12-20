#define NOMINMAX
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include "openvr.h"
#include "DeviceStateCommandSender.h"
#include "IDeviceStateEventReceiver.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <random>
#include <string>
#include <thread>
#include <unordered_map>

static const double HMD_POS_MAX_METERS = 0.3;
static const double HMD_ROT_MAX_DEGREES = 120.0;
static const double CTRL_RADIUS_MIN_METERS = 0.25;
static const double CTRL_RADIUS_MAX_METERS = 0.8;
static const double CTRL_VERTICAL_SCALE = 0.7;
static const double CTRL_ROT_MAX_DEGREES = 180.0;
static const double JITTER_SEC = 0.05;
static const double MIN_SEND_INTERVAL_SEC = 0.008;

using Clock = std::chrono::steady_clock;

static Clock::duration secs(double s) {
    return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s));
}

class GlitchReceiver : public IDeviceStateEventReceiver {
public:
    explicit GlitchReceiver(DeviceStateCommandSender& s) : sender(s), rng(std::random_device{}()) {}
    std::atomic<bool> enabled{false};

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

        DevicePose base = newPose;
        auto nat = sender.getNaturalDevicePose(idx);
        if (nat.has_value()) base = *nat;

        auto now = Clock::now();
        State& st = states[idx];
        st.controller = isCtrl;
        update(st, now);

        DevicePose out = base;
        if (isCtrl && headValid) {
            for (int i = 0; i < 3; i++) out.vecPosition[i] = headPos[i] + st.dp[i];
        } else {
            for (int i = 0; i < 3; i++) out.vecPosition[i] += st.dp[i];
        }
        out.qRotation = mul(st.dq, base.qRotation);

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

    DeviceStateCommandSender& sender;
    std::mt19937 rng;
    std::unordered_map<uint32_t, State> states;
    double headPos[3] = {0, 0, 0};
    bool headValid = false;

    double uni(double a, double b) { return std::uniform_real_distribution<double>(a, b)(rng); }

    static bool samePose(const DevicePose& a, const DevicePose& b) {
        return a.vecPosition[0] == b.vecPosition[0] && a.vecPosition[1] == b.vecPosition[1] &&
               a.vecPosition[2] == b.vecPosition[2] && a.qRotation.w == b.qRotation.w &&
               a.qRotation.x == b.qRotation.x && a.qRotation.y == b.qRotation.y &&
               a.qRotation.z == b.qRotation.z;
    }

    static DeviceQuaternion mul(const DeviceQuaternion& a, const DeviceQuaternion& b) {
        DeviceQuaternion r;
        r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
        r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
        r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
        r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
        return r;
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
        double ang = uni(-maxDeg, maxDeg) * 3.14159265358979 / 180.0;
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

int main(int argc, char** argv) {
    std::string flagPath = (argc > 1) ? argv[1] : "D:\\conduit\\glitch.on";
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

    GlitchReceiver receiver(sender);
    g_receiver = &receiver;
    sender.addEventListener(receiver);

    std::cout << "Ready. Glitching is ON while this file exists: " << flagPath << "\n";
    bool last = false;
    while (true) {
        std::error_code ec;
        bool on = std::filesystem::exists(flagPath, ec);
        receiver.enabled = on;
        if (on != last) {
            std::cout << (on ? "Glitching ON\n" : "Glitching OFF\n");
            last = on;
        }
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
