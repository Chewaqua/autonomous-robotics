#pragma once
// Native Win32 OpenGL viewer for the live C++ MuJoCo control loop.
#ifdef _WIN32
#include <mujoco/mujoco.h>
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <chrono>

class HumanoidWin32Viewer {
public:
    explicit HumanoidWin32Viewer(const mjModel* model);
    ~HumanoidWin32Viewer();
    HumanoidWin32Viewer(const HumanoidWin32Viewer&) = delete;
    HumanoidWin32Viewer& operator=(const HumanoidWin32Viewer&) = delete;
    // Must be called from the same thread running the simulation.
    // Return false if user requests early exit.
    bool draw(const mjModel* model, mjData* data);
    void holdUntilClosed();
    static LRESULT CALLBACK wndProc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam);
private:
    bool pump();
    HWND hwnd_ = nullptr;
    HDC dc_ = nullptr;
    HGLRC gl_ = nullptr;
    bool open_ = true;
    bool dragging_ = false;
    int lastMouseX_ = 0;
    int lastMouseY_ = 0;
    double lastDrawSimTime_ = -1;
    std::chrono::steady_clock::time_point start_;
    mjvCamera camera_{};
    mjvOption option_{};
    mjvScene scene_{};
    mjrContext context_{};
    bool mujocoReady_ = false;
};
#endif
