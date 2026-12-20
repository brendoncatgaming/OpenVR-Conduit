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

static const double POS_MAX_METERS = 0.3;
static const double ROT_MAX_DEGREES = 45.0;
static const double JITTER_SEC = 0.05;
static const double MIN_SEND_INTERVAL_SEC = 0.008;
static const bool CONSTANT_GLITCH = true;
static const double GLITCH_MIN_SEC = 0.15, GLITCH_MAX_SEC = 0.9;
static const double QUIET_MIN_SEC = 0.5, QUIET_MAX_SEC = 4.0;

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
        if (cls != vr::TrackedDeviceClass_HMD && cls != vr::TrackedDeviceClass_Controller) return;
        if (!newPose.poseIsValid) return;

        DevicePose base = newPose;
        auto nat = sender.getNaturalDevicePose(idx);
        if (nat.has_value()) base = *nat;

        auto now = Clock::now();
        State& st = states[idx];
        update(st, now);

        DevicePose out = base;
        if (st.glitching) {
            for (int i = 0; i < 3; i++) out.vecPosition[i] += st.dp[i];
            out.qRotation = mul(st.dq, base.qRotation);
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
        bool init = false;
        bool overridden = false;
        bool glitching = false;
        bool hasSent = false;
        Clock::time_point nextToggle{};
        Clock::time_point nextJitter{};
        Clock::time_point lastSend{};
        double dp[3] = {0, 0, 0};
        DeviceQuaternion dq;
        DevicePose lastOut;
    };

    DeviceStateCommandSender& sender;
    std::mt19937 rng;
    std::unordered_map<uint32_t, State> states;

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

    void randomize(State& st) {
        for (int i = 0; i < 3; i++) st.dp[i] = uni(-POS_MAX_METERS, POS_MAX_METERS);
        double ax = uni(-1, 1), ay = uni(-1, 1), az = uni(-1, 1);
        double len = std::sqrt(ax * ax + ay * ay + az * az);
        if (len < 1e-6) { ax = 0; ay = 1; az = 0; len = 1; }
        ax /= len; ay /= len; az /= len;
        double ang = uni(-ROT_MAX_DEGREES, ROT_MAX_DEGREES) * 3.14159265358979 / 180.0;
        double s = std::sin(ang / 2.0);
        st.dq.w = std::cos(ang / 2.0);
        st.dq.x = ax * s;
        st.dq.y = ay * s;
        st.dq.z = az * s;
    }

    void update(State& st, Clock::time_point now) {
        if (CONSTANT_GLITCH) {
            st.glitching = true;
        } else {
            if (!st.init) {
                st.init = true;
                st.nextToggle = now + secs(uni(QUIET_MIN_SEC, QUIET_MAX_SEC));
            }
            if (now >= st.nextToggle) {
                if (st.glitching) {
                    st.glitching = false;
                    st.nextToggle = now + secs(uni(QUIET_MIN_SEC, QUIET_MAX_SEC));
                } else {
                    st.glitching = true;
                    st.nextToggle = now + secs(uni(GLITCH_MIN_SEC, GLITCH_MAX_SEC));
                    st.nextJitter = now;
                }
            }
        }
        if (st.glitching && now >= st.nextJitter) {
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
