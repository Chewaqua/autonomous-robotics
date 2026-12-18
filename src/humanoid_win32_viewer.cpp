#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include "humanoid_win32_viewer.h"
#include <GL/gl.h>
#include <windowsx.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
constexpr wchar_t CLASS_NAME[] = L"AutonomousRoboticsNativeMuJoCoViewer";
LRESULT CALLBACK defaultProc(HWND w, UINT m, WPARAM wp, LPARAM lp) {
    return DefWindowProcW(w, m, wp, lp);
}
void registerViewerClass() {
    WNDCLASSW wc{};
    wc.style = CS_OWNDC;
    wc.lpfnWndProc = &HumanoidWin32Viewer::wndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = CLASS_NAME;
    wc.hCursor = LoadCursor(nullptr, IDC_ARROW);
    if (!RegisterClassW(&wc) && GetLastError() != ERROR_CLASS_ALREADY_EXISTS) {
        throw std::runtime_error("RegisterClassW failed for MuJoCo viewer");
    }
}
} // namespace

HumanoidWin32Viewer::HumanoidWin32Viewer(const mjModel* m) {
    // Register without GLFW or any additional vcpkg dependency.
    registerViewerClass();
    hwnd_ = CreateWindowExW(0, CLASS_NAME, L"C++ MuJoCo: LQR Humanoid (live)",
                            WS_OVERLAPPEDWINDOW | WS_VISIBLE, CW_USEDEFAULT, CW_USEDEFAULT,
                            1120, 820, nullptr, nullptr, GetModuleHandleW(nullptr), this);
    if (!hwnd_) throw std::runtime_error("CreateWindowExW failed");
    try {
        dc_ = GetDC(hwnd_);
        if (!dc_) throw std::runtime_error("GetDC failed");
        PIXELFORMATDESCRIPTOR pfd{};
        pfd.nSize = sizeof(pfd);
        pfd.nVersion = 1;
        pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
        pfd.iPixelType = PFD_TYPE_RGBA;
        pfd.cColorBits = 24;
        pfd.cDepthBits = 24;
        pfd.iLayerType = PFD_MAIN_PLANE;
        const int format = ChoosePixelFormat(dc_, &pfd);
        if (!format || !SetPixelFormat(dc_, format, &pfd))
            throw std::runtime_error("Unable to select an OpenGL pixel format");
        gl_ = wglCreateContext(dc_);
        if (!gl_ || !wglMakeCurrent(dc_, gl_))
            throw std::runtime_error("Unable to create OpenGL rendering context");
        mjv_defaultCamera(&camera_);
        mjv_defaultOption(&option_);
        mjv_defaultScene(&scene_);
        mjr_defaultContext(&context_);
        camera_.type = mjCAMERA_FREE;
        camera_.lookat[0] = m->stat.center[0];
        camera_.lookat[1] = m->stat.center[1];
        camera_.lookat[2] = 1.0;
        camera_.distance = 3.5;
        camera_.azimuth = 90;
        camera_.elevation = -15;
        mjv_makeScene(m, &scene_, 1500);
        mjr_makeContext(m, &context_, mjFONTSCALE_150);
        mujocoReady_ = true;
        start_ = std::chrono::steady_clock::now();
    } catch (...) {
        if (gl_ && dc_) wglMakeCurrent(dc_, gl_);
        if (mujocoReady_) { mjr_freeContext(&context_); mjv_freeScene(&scene_); }
        if (gl_) { wglMakeCurrent(nullptr, nullptr); wglDeleteContext(gl_); }
        if (dc_ && hwnd_) ReleaseDC(hwnd_, dc_);
        if (hwnd_) DestroyWindow(hwnd_);
        hwnd_ = nullptr; dc_ = nullptr; gl_ = nullptr;
        throw;
    }
}

HumanoidWin32Viewer::~HumanoidWin32Viewer() {
    if (gl_ && dc_) wglMakeCurrent(dc_, gl_);
    if (mujocoReady_) {
        mjr_freeContext(&context_);
        mjv_freeScene(&scene_);
    }
    if (gl_) {
        wglMakeCurrent(nullptr, nullptr);
        wglDeleteContext(gl_);
        gl_ = nullptr;
    }
    if (dc_ && hwnd_) ReleaseDC(hwnd_, dc_);
    dc_ = nullptr;
    if (hwnd_) DestroyWindow(hwnd_);
    hwnd_ = nullptr;
}

LRESULT CALLBACK HumanoidWin32Viewer::wndProc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam) {
    auto* viewer = reinterpret_cast<HumanoidWin32Viewer*>(GetWindowLongPtrW(hwnd, GWLP_USERDATA));
    if (msg == WM_NCCREATE) {
        auto* cs = reinterpret_cast<CREATESTRUCTW*>(lparam);
        viewer = reinterpret_cast<HumanoidWin32Viewer*>(cs->lpCreateParams);
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(viewer));
        return TRUE;
    }
    if (!viewer) return defaultProc(hwnd, msg, wparam, lparam);
    switch (msg) {
        case WM_CLOSE: viewer->open_ = false; return 0;
        case WM_KEYDOWN: if (wparam == VK_ESCAPE) {viewer->open_ = false; return 0;} break;
        case WM_LBUTTONDOWN:
            viewer->dragging_ = true;
            viewer->lastMouseX_ = GET_X_LPARAM(lparam);
            viewer->lastMouseY_ = GET_Y_LPARAM(lparam);
            SetCapture(hwnd);
            return 0;
        case WM_LBUTTONUP: viewer->dragging_ = false; ReleaseCapture(); return 0;
        case WM_MOUSEMOVE:
            if (viewer->dragging_) {
                const int x = GET_X_LPARAM(lparam), y = GET_Y_LPARAM(lparam);
                viewer->camera_.azimuth += (x - viewer->lastMouseX_) * 0.35;
                viewer->camera_.elevation = std::clamp(viewer->camera_.elevation +
                                              (y - viewer->lastMouseY_) * 0.35, -89.0, 89.0);
                viewer->lastMouseX_ = x;
                viewer->lastMouseY_ = y;
            }
            return 0;
        case WM_MOUSEWHEEL:
            viewer->camera_.distance *= (GET_WHEEL_DELTA_WPARAM(wparam) > 0) ? 0.9 : 1.1;
            viewer->camera_.distance = std::clamp(viewer->camera_.distance, 0.6, 30.0);
            return 0;
    }
    return defaultProc(hwnd, msg, wparam, lparam);
}

bool HumanoidWin32Viewer::pump() {
    MSG message{};
    while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE)) {
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    return open_;
}

bool HumanoidWin32Viewer::draw(const mjModel* m, mjData* d) {
    if (!pump()) return false;
    // Pace simulation against its own clock; no physics is computed by rendering.
    std::this_thread::sleep_until(start_ + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(d->time)));
    if (!pump()) return false;
    if (lastDrawSimTime_ >= 0 && d->time - lastDrawSimTime_ < 1.0/60.0 && d->time < 4.999)
        return true;
    lastDrawSimTime_ = d->time;
    RECT rect{};
    GetClientRect(hwnd_, &rect);
    const int width = std::max(1L, rect.right - rect.left);
    const int height = std::max(1L, rect.bottom - rect.top);
    mjv_updateScene(m, d, &option_, nullptr, &camera_, mjCAT_ALL, &scene_);
    mjrRect viewport{0, 0, width, height};
    mjr_render(viewport, &scene_, &context_);
    SwapBuffers(dc_);
    return true;
}

void HumanoidWin32Viewer::holdUntilClosed() {
    while (pump()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
}
#endif
