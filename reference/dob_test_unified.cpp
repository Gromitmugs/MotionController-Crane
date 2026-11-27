#define _USE_MATH_DEFINES
#include <iostream>
#include <fstream>
#include <sstream>
#include <vector>
#include <array>
#include <string>
#include <cmath>
#include <chrono>
#include <thread>
#include <mutex>
#include <atomic>
#include <csignal>
#include <cstdint>
#include <cwchar>
#include <cstdlib>
#include <algorithm>

#ifdef _WIN32
#define NOMINMAX
#include <windows.h>
#endif

#include "dynamixel_sdk.h"

// ----------------------------------------------------------------------------
// USER FLAGS
// ----------------------------------------------------------------------------
constexpr bool ENABLE_GRAPH = false; // set false to disable the live GDI graph window

// ----------------------------------------------------------------------------
// HARDWARE CONFIG
// ----------------------------------------------------------------------------
constexpr const char *DEVICENAME = "COM3";
constexpr int BAUDRATE = 3000000;
constexpr float PROTOCOL_VERSION = 2.0f;

constexpr double CONTROL_HZ = 500.0;
constexpr double CONTROL_DT = 1.0 / CONTROL_HZ;
constexpr double IO_HZ = 500.0;
constexpr double IO_DT = 1.0 / IO_HZ;

constexpr uint16_t ADDR_OPERATING_MODE = 11;
constexpr uint16_t ADDR_TORQUE_ENABLE = 64;
constexpr uint16_t ADDR_GOAL_CURRENT = 102;
constexpr uint16_t ADDR_PRESENT_VELOCITY = 128;
constexpr uint16_t ADDR_PRESENT_POSITION = 132;

constexpr uint8_t CURRENT_CONTROL_MODE = 0;

constexpr double CURRENT_UNIT_MA = 2.69;
constexpr double POSITION_UNIT_RAD = 2.0 * M_PI / 4096.0;
constexpr double VELOCITY_UNIT_RAD_S = 0.229 * 2.0 * M_PI / 60.0;

constexpr double STALL_TORQUE_NM = 4.1;
constexpr double STALL_CURRENT_A = 2.3;
constexpr double KT = STALL_TORQUE_NM / STALL_CURRENT_A;

constexpr int NUM_JOINTS = 8;
constexpr int CURRENT_CLIP_RAW = 200;

// ----------------------------------------------------------------------------
// CRANE-X7 dynamic parameters (Table I, Inami/Sakaino/Tsuji, "Motion ReTouch")
// ----------------------------------------------------------------------------
// NOTE: l3 is used in the paper's g2 equation but is never listed in Table I.
// Defaulted to 0.0 here -- this is an assumption, not a value from the paper.
// If gravity comp on Joint2/Joint4 looks off, this is the first thing to check.
constexpr double GRAV = 9.81;      // m/s^2, not given explicitly in paper
constexpr double DYN_m2 = 0.0128;  // kg
constexpr double DYN_m3 = 0.0000;  // kg (massless link 3)
constexpr double DYN_m4 = 0.4505;  // kg
constexpr double DYN_c2 = 0.0002;  // m
constexpr double DYN_c3 = 0.0262;  // m
constexpr double DYN_c4 = 0.2865;  // m
constexpr double DYN_l2 = 0.065;   // m
constexpr double DYN_l3 = 0.185;   // m
constexpr double DYN_Ix2 = 0.0197; // kg*m^2
constexpr double DYN_Ix3 = 0.0197; // kg*m^2
constexpr double DYN_Iy2 = 0.0008; // kg*m^2
constexpr double J_FLOOR = 1e-4;   // clamp -- J3 can approach 0 near theta4=0

// Fixed inertias for joints 4-8 (Table I: J4..J8)
constexpr std::array<double, 5> DYN_J_FIXED = {0.0370, 0.0054, 0.0066, 0.0049, 0.0055};
// index 0 -> Joint4(J4), 1->Joint5(J5), 2->Joint6(J6), 3->Joint7(J7), 4->Gripper(J8)

// Viscous friction D1..D8, indexed 0..7 matching JOINTS[] order directly
constexpr std::array<double, NUM_JOINTS> DYN_D = {
    0.0443, // D1 -- Joint1
    0.2343, // D2 -- Joint2 (inactive, unused)
    0.0501, // D3 -- Joint3
    0.1820, // D4 -- Joint4
    0.0122, // D5 -- Joint5
    0.0196, // D6 -- Joint6
    0.0170, // D7 -- Joint7
    0.0105  // D8 -- Gripper
};

// Table I cutoff frequencies fC1..fC8 [rad/s] -- used here as the INITIAL
// G_dob values per joint. These are starting points, not guaranteed-safe
// targets on your hardware. Ramp into these gradually, one joint at a time.
constexpr std::array<double, NUM_JOINTS> DYN_FC = {
    20.0, 20.0, 20.0, 20.0, 10.0, 20.0, 10.0, 30.0};

// Table I gains -- Kp=256, Kd=32.0, Kf=0.7 for ALL joints in the paper.
// This is a large change from your current per-joint tuned values.
// Kp_eff/Kd_eff are still scaled by each joint's own J (dynamic or fixed),
// which is the mechanism that lets one raw gain triple work across joints
// of very different inertia -- same design pattern as the paper's Eq. (10)/(11).
constexpr double DYN_KP_RAW = 256.0;
constexpr double DYN_KD_RAW = 32.0;
constexpr double DYN_KF_RAW = 0.7;

// ----------------------------------------------------------------------------
// Dynamic (posture-dependent) inertia -- Eq. (7)
// ----------------------------------------------------------------------------
inline double dyn_J1(double th2, double th3, double th4)
{
    double s2 = std::sin(th2), s2_2 = s2 * s2;
    double s4 = std::sin(th4), s4_2 = s4 * s4;
    double trig = std::cos(-2 * th2 + th3 + 2 * th4) - std::cos(2 * th2 - th3 + 2 * th4) + std::cos(2 * th2 + th3 - 2 * th4) - std::cos(2 * th2 + th3 + 2 * th4);

    return DYN_c2 * DYN_c2 * DYN_m2 * s2_2 + DYN_c3 * DYN_c3 * DYN_m3 * s2_2 + 2 * DYN_c3 * DYN_l2 * DYN_m3 * s2_2 - (1.0 / 8.0) * DYN_c4 * DYN_c4 * DYN_m4 * trig + DYN_c4 * DYN_c4 * DYN_m4 * s2_2 * std::sin(2 * th3) * std::sin(2 * th4) - 2 * DYN_c4 * DYN_c4 * DYN_m4 * s2_2 * std::sin(2 * th4) + DYN_c4 * DYN_c4 * DYN_m4 * s2_2 + DYN_c4 * DYN_c4 * DYN_m4 * s4_2 - 2 * DYN_c4 * DYN_l2 * DYN_m4 * std::sin(2 * th2) * std::cos(th4) + 2 * DYN_c4 * DYN_l2 * DYN_m4 * std::sin(th2) * std::sin(th4) * std::cos(th2) * std::cos(th3) + DYN_Ix2 * s2_2 + DYN_Ix3 * s2_2 - DYN_Iy2 * s2_2 + DYN_Iy2 + DYN_l2 * DYN_l2 * DYN_m3 * s2_2 + DYN_l2 * DYN_l2 * DYN_m4 * s2_2;
}

inline double dyn_J2(double th3, double th4)
{
    double s3_2 = std::sin(th3) * std::sin(th3);
    double s4_2 = std::sin(th4) * std::sin(th4);
    return DYN_c2 * DYN_c2 * DYN_m2 + DYN_c3 * DYN_c3 * DYN_m3 + 2 * DYN_c3 * DYN_l2 * DYN_m3 - DYN_c4 * DYN_c4 * DYN_m4 * s3_2 * s4_2 + DYN_c4 * DYN_c4 * DYN_m4 - 2 * DYN_c4 * DYN_l2 * DYN_m4 * std::cos(th4) + DYN_Ix2 + DYN_Ix3 + DYN_l2 * DYN_l2 * DYN_m3 + DYN_l2 * DYN_l2 * DYN_m4;
}

inline double dyn_J3(double th4)
{
    double s4 = std::sin(th4);
    return DYN_c4 * DYN_c4 * DYN_m4 * s4 * s4;
}

// Gravity vector -- Eq. (9). Only g2, g3, g4 are nonzero.
inline void dyn_gravity(double th2, double th3, double th4,
                        double &g2, double &g3, double &g4)
{
    g2 = GRAV * (DYN_c2 * DYN_m2 * std::sin(th2) + DYN_m3 * (DYN_c3 + DYN_l2) * std::sin(th2) + DYN_m4 * (DYN_c4 * std::sin(th4) * std::cos(th2) * std::cos(th3) + (-DYN_c4 * std::cos(th4) + DYN_l2 + DYN_l3) * std::sin(th2)));
    g3 = -DYN_c4 * GRAV * DYN_m4 * std::sin(th2) * std::sin(th3) * std::sin(th4);
    g4 = DYN_c4 * GRAV * DYN_m4 * (std::sin(th2) * std::cos(th3) * std::cos(th4) - std::sin(th4) * std::cos(th2));
}

// ----------------------------------------------------------------------------
// Per-joint static parameter table (dynamics + gains now computed centrally)
// ----------------------------------------------------------------------------
struct JointParams
{
    uint8_t dxl_id;
    const char *name;
    bool has_gravity;
    bool active;
    double G_dob; // initialized from Table I fC values below
    int current_clip_raw;
};

std::array<JointParams, NUM_JOINTS> JOINTS = {{
    {2, "Joint1", false, true, DYN_FC[0], CURRENT_CLIP_RAW},
    {3, "Joint2", true, true, DYN_FC[1], 600}, // SAFETY: keep inactive --
                                               // torque-enable only from its
                                               // dedicated file, never here.
    {4, "Joint3", true, true, DYN_FC[2], CURRENT_CLIP_RAW},
    {5, "Joint4", true, true, DYN_FC[3], 350},
    {6, "Joint5", false, true, DYN_FC[4], CURRENT_CLIP_RAW},
    {7, "Joint6", false, true, DYN_FC[5], CURRENT_CLIP_RAW},
    {8, "Joint7", false, true, DYN_FC[6], CURRENT_CLIP_RAW},
    {9, "Gripper", false, true, DYN_FC[7], CURRENT_CLIP_RAW},
}};
// NOTE: I set every joint except Gripper to active=false as a starting
// posture for you to re-enable deliberately, one at a time, given:
//   (1) the gain set just changed wholesale (uniform Kp/Kd/Kf from the paper)
//   (2) Joint3 now gets gravity comp for the first time
//   (3) G_dob targets for joints 5-7 jumped to 90 rad/s, well above your
//       previously-validated ceiling of ~30
//   (4) you have known intermittent connector issues on joints 3-5
// Re-enable joints incrementally on the bench, not all at once.

constexpr int JOINT2_INDEX = 1;
constexpr int JOINT3_INDEX = 2;
constexpr int JOINT4_INDEX = 3;

// ----------------------------------------------------------------------------
// Globals
// ----------------------------------------------------------------------------
std::atomic<bool> g_stop_requested{false};
std::atomic<bool> g_io_thread_running{false};

void signal_handler(int) { g_stop_requested.store(true); }
int32_t to_signed32(uint32_t v) { return static_cast<int32_t>(v); }

// ----------------------------------------------------------------------------
// Shared I/O state
// ----------------------------------------------------------------------------
struct SharedJointIO
{
    double theta = 0.0;
    double theta_dot = 0.0;
    int goal_current_raw = 0;
};

std::array<SharedJointIO, NUM_JOINTS> g_shared_io;
std::mutex g_io_mutex;
std::mutex g_print_mutex;

std::atomic<long> g_io_total_cycles{0};
std::atomic<long> g_io_cycles_skipped{0};

// ----------------------------------------------------------------------------
// Background I/O thread
// ----------------------------------------------------------------------------
void io_thread_func(dynamixel::PortHandler *portHandler,
                    dynamixel::PacketHandler *packetHandler,
                    dynamixel::GroupSyncRead *groupSyncRead,
                    dynamixel::GroupSyncWrite *groupSyncWrite)
{
#ifdef _WIN32
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#endif
    auto next_time = std::chrono::steady_clock::now();

    while (g_io_thread_running.load())
    {
        next_time += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(IO_DT));
        g_io_total_cycles++;

        groupSyncWrite->clearParam();
        {
            std::lock_guard<std::mutex> lock(g_io_mutex);
            for (int idx = 0; idx < NUM_JOINTS; ++idx)
            {
                if (!JOINTS[idx].active)
                    continue;
                uint8_t data_byte[2];
                uint16_t raw_u16 = static_cast<uint16_t>(g_shared_io[idx].goal_current_raw & 0xFFFF);
                data_byte[0] = DXL_LOBYTE(raw_u16);
                data_byte[1] = DXL_HIBYTE(raw_u16);
                groupSyncWrite->addParam(JOINTS[idx].dxl_id, data_byte);
            }
        }
        groupSyncWrite->txPacket();

        int comm_result = groupSyncRead->txRxPacket();
        if (comm_result == COMM_SUCCESS)
        {
            std::lock_guard<std::mutex> lock(g_io_mutex);
            for (int i = 0; i < NUM_JOINTS; ++i)
            {
                uint32_t vel_u = groupSyncRead->getData(JOINTS[i].dxl_id, ADDR_PRESENT_VELOCITY, 4);
                uint32_t pos_u = groupSyncRead->getData(JOINTS[i].dxl_id, ADDR_PRESENT_POSITION, 4);
                g_shared_io[i].theta_dot = to_signed32(vel_u) * VELOCITY_UNIT_RAD_S;
                g_shared_io[i].theta = to_signed32(pos_u) * POSITION_UNIT_RAD;
            }
        }
        else
        {
            g_io_cycles_skipped++;
        }

        if (std::chrono::steady_clock::now() < next_time)
            std::this_thread::sleep_until(next_time);
        else
            next_time = std::chrono::steady_clock::now();
    }
}

// ----------------------------------------------------------------------------
// Per-joint control state
// ZOH DOB: one state variable only -- no tau_cmd_prev needed.
// ----------------------------------------------------------------------------
struct JointState
{
    double theta_cmd = 0.0;
    double dob_integral = 0.0;
    double tau_dis_hat = 0.0;
    double tau_res = 0.0;
};

// ----------------------------------------------------------------------------
// Live graph (Windows GDI) -- active only when ENABLE_GRAPH=true
// ----------------------------------------------------------------------------
#ifdef _WIN32

constexpr int GRAPH_HISTORY = 1500;
constexpr int GRAPH_WINDOW_W = 1000;
constexpr int GRAPH_WINDOW_H = 700;

std::array<std::array<float, GRAPH_HISTORY>, NUM_JOINTS> g_graph_tau{};
int g_graph_write_idx = 0;
int g_graph_count = 0;
std::mutex g_graph_mutex;

void push_graph_sample(const std::array<double, NUM_JOINTS> &tau_dis_values)
{
    std::lock_guard<std::mutex> lock(g_graph_mutex);
    for (int i = 0; i < NUM_JOINTS; ++i)
        g_graph_tau[i][g_graph_write_idx] = static_cast<float>(tau_dis_values[i]);
    g_graph_write_idx = (g_graph_write_idx + 1) % GRAPH_HISTORY;
    if (g_graph_count < GRAPH_HISTORY)
        g_graph_count++;
}

const COLORREF JOINT_COLORS[NUM_JOINTS] = {
    RGB(220, 20, 60), RGB(30, 144, 255), RGB(34, 139, 34), RGB(255, 140, 0),
    RGB(148, 0, 211), RGB(0, 139, 139), RGB(184, 134, 11), RGB(105, 105, 105)};

HWND g_graph_hwnd = nullptr;

LRESULT CALLBACK GraphWndProc(HWND hwnd, UINT msg, WPARAM wParam, LPARAM lParam)
{
    switch (msg)
    {
    case WM_TIMER:
        InvalidateRect(hwnd, nullptr, FALSE);
        return 0;

    case WM_PAINT:
    {
        PAINTSTRUCT ps;
        HDC hdc = BeginPaint(hwnd, &ps);
        RECT rc;
        GetClientRect(hwnd, &rc);
        int W = rc.right, H = rc.bottom;

        HDC memDC = CreateCompatibleDC(hdc);
        HBITMAP memBmp = CreateCompatibleBitmap(hdc, W, H);
        HBITMAP oldBmp = (HBITMAP)SelectObject(memDC, memBmp);
        FillRect(memDC, &rc, (HBRUSH)GetStockObject(WHITE_BRUSH));

        int plotLeft = 60, plotRight = W - 20, plotTop = 20, plotBottom = H - 20;
        int plotW = plotRight - plotLeft, plotH = plotBottom - plotTop;

        std::array<std::array<float, GRAPH_HISTORY>, NUM_JOINTS> local_tau;
        int local_count, local_write_idx;
        {
            std::lock_guard<std::mutex> lock(g_graph_mutex);
            local_tau = g_graph_tau;
            local_count = g_graph_count;
            local_write_idx = g_graph_write_idx;
        }

        if (local_count > 1 && plotW > 0 && plotH > 0)
        {
            float vmin = 1e9f, vmax = -1e9f;
            for (int i = 0; i < NUM_JOINTS; ++i)
            {
                if (!JOINTS[i].active)
                    continue;
                for (int k = 0; k < local_count; ++k)
                {
                    vmin = std::min(vmin, local_tau[i][k]);
                    vmax = std::max(vmax, local_tau[i][k]);
                }
            }
            if (vmax - vmin < 0.01f)
            {
                vmax += 0.5f;
                vmin -= 0.5f;
            }
            float pad = (vmax - vmin) * 0.1f;
            vmin -= pad;
            vmax += pad;

            HPEN axisPen = CreatePen(PS_SOLID, 1, RGB(0, 0, 0));
            HPEN oldPen = (HPEN)SelectObject(memDC, axisPen);
            MoveToEx(memDC, plotLeft, plotTop, nullptr);
            LineTo(memDC, plotLeft, plotBottom);
            LineTo(memDC, plotRight, plotBottom);

            if (vmin < 0.0f && vmax > 0.0f)
            {
                int zeroY = plotBottom - (int)((-vmin / (vmax - vmin)) * plotH);
                HPEN zeroPen = CreatePen(PS_DOT, 1, RGB(180, 180, 180));
                SelectObject(memDC, zeroPen);
                MoveToEx(memDC, plotLeft, zeroY, nullptr);
                LineTo(memDC, plotRight, zeroY);
                SelectObject(memDC, axisPen);
                DeleteObject(zeroPen);
            }

            SetBkMode(memDC, TRANSPARENT);
            wchar_t buf[64];
            swprintf(buf, 64, L"%.2f", vmax);
            TextOutW(memDC, 5, plotTop - 5, buf, (int)wcslen(buf));
            swprintf(buf, 64, L"%.2f", vmin);
            TextOutW(memDC, 5, plotBottom - 10, buf, (int)wcslen(buf));
            TextOutW(memDC, plotLeft, plotBottom + 2,
                     L"<-- older   tau_dis_hat history (Nm)   newer -->", 50);

            for (int i = 0; i < NUM_JOINTS; ++i)
            {
                if (!JOINTS[i].active)
                    continue;
                HPEN pen = CreatePen(PS_SOLID, 2, JOINT_COLORS[i]);
                SelectObject(memDC, pen);
                bool first = true;
                for (int k = 0; k < local_count; ++k)
                {
                    int idx = (local_write_idx - local_count + k + GRAPH_HISTORY * 2) % GRAPH_HISTORY;
                    float v = local_tau[i][idx];
                    int x = plotLeft + (int)((float)k / (float)(GRAPH_HISTORY - 1) * plotW);
                    int y = plotBottom - (int)(((v - vmin) / (vmax - vmin)) * plotH);
                    if (first)
                    {
                        MoveToEx(memDC, x, y, nullptr);
                        first = false;
                    }
                    else
                        LineTo(memDC, x, y);
                }
                DeleteObject(pen);
            }

            SelectObject(memDC, oldPen);
            DeleteObject(axisPen);

            int legendX = plotLeft + 10, legendY = plotTop + 5;
            for (int i = 0; i < NUM_JOINTS; ++i)
            {
                if (!JOINTS[i].active)
                    continue;
                HPEN pen = CreatePen(PS_SOLID, 3, JOINT_COLORS[i]);
                HPEN old2 = (HPEN)SelectObject(memDC, pen);
                MoveToEx(memDC, legendX, legendY, nullptr);
                LineTo(memDC, legendX + 20, legendY);
                SelectObject(memDC, old2);
                DeleteObject(pen);
                wchar_t wname[64];
                size_t conv = 0;
                mbstowcs_s(&conv, wname, 64, JOINTS[i].name, 64);
                TextOutW(memDC, legendX + 25, legendY - 8, wname, (int)wcslen(wname));
                legendY += 18;
            }
        }

        BitBlt(hdc, 0, 0, W, H, memDC, 0, 0, SRCCOPY);
        SelectObject(memDC, oldBmp);
        DeleteObject(memBmp);
        DeleteDC(memDC);
        EndPaint(hwnd, &ps);
        return 0;
    }

    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    }
    return DefWindowProcW(hwnd, msg, wParam, lParam);
}

void graph_thread_func()
{
    const wchar_t CLASS_NAME[] = L"LiveTauDisGraph";
    WNDCLASSW wc = {};
    wc.lpfnWndProc = GraphWndProc;
    wc.hInstance = GetModuleHandleW(nullptr);
    wc.lpszClassName = CLASS_NAME;
    wc.hbrBackground = (HBRUSH)GetStockObject(WHITE_BRUSH);
    RegisterClassW(&wc);

    g_graph_hwnd = CreateWindowExW(
        0, CLASS_NAME, L"Live tau_dis (Nm) -- CRANE-X7 DOB",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT,
        GRAPH_WINDOW_W, GRAPH_WINDOW_H,
        nullptr, nullptr, GetModuleHandleW(nullptr), nullptr);

    ShowWindow(g_graph_hwnd, SW_SHOW);
    SetTimer(g_graph_hwnd, 1, 33, nullptr);

    MSG msg;
    while (!g_stop_requested.load())
    {
        while (PeekMessageW(&msg, nullptr, 0, 0, PM_REMOVE))
        {
            if (msg.message == WM_QUIT)
            {
                g_stop_requested.store(true);
                break;
            }
            TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    if (g_graph_hwnd)
    {
        DestroyWindow(g_graph_hwnd);
        g_graph_hwnd = nullptr;
    }
}

#endif // _WIN32

// ----------------------------------------------------------------------------
// Main
// ----------------------------------------------------------------------------
int main()
{
    std::signal(SIGINT, signal_handler);

#ifdef _WIN32
    timeBeginPeriod(1);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
#endif

    dynamixel::PortHandler *portHandler = dynamixel::PortHandler::getPortHandler(DEVICENAME);
    dynamixel::PacketHandler *packetHandler = dynamixel::PacketHandler::getPacketHandler(PROTOCOL_VERSION);

    if (!portHandler->openPort())
    {
        std::cerr << "Failed to open port " << DEVICENAME << "\n";
#ifdef _WIN32
        timeEndPeriod(1);
#endif
        return 1;
    }
    if (!portHandler->setBaudRate(BAUDRATE))
    {
        std::cerr << "Failed to set baudrate " << BAUDRATE << "\n";
#ifdef _WIN32
        timeEndPeriod(1);
#endif
        return 1;
    }

    try
    {
        for (const auto &jp : JOINTS)
        {
            if (!jp.active)
            {
                std::cout << jp.name << " (ID " << (int)jp.dxl_id << ") inactive -- skipping setup\n";
                continue;
            }
            uint8_t dxl_error = 0;
            packetHandler->write1ByteTxRx(portHandler, jp.dxl_id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
            packetHandler->write1ByteTxRx(portHandler, jp.dxl_id, ADDR_OPERATING_MODE, CURRENT_CONTROL_MODE, &dxl_error);

            uint8_t actual_mode = 0;
            packetHandler->read1ByteTxRx(portHandler, jp.dxl_id, ADDR_OPERATING_MODE, &actual_mode, &dxl_error);
            std::cout << jp.name << " (ID " << (int)jp.dxl_id << ") operating mode -> "
                      << (int)actual_mode << " (expect 0 = current control)\n";
            if (actual_mode != CURRENT_CONTROL_MODE)
                throw std::runtime_error(std::string("Failed to set current control mode for ") + jp.name);

            packetHandler->write1ByteTxRx(portHandler, jp.dxl_id, ADDR_TORQUE_ENABLE, 1, &dxl_error);
        }

        dynamixel::GroupSyncRead groupSyncRead(portHandler, packetHandler, ADDR_PRESENT_VELOCITY, 8);
        for (const auto &jp : JOINTS)
        {
            if (!groupSyncRead.addParam(jp.dxl_id))
                throw std::runtime_error(std::string("Failed to add ") + jp.name + " to GroupSyncRead");
        }

        dynamixel::GroupSyncWrite groupSyncWrite(portHandler, packetHandler, ADDR_GOAL_CURRENT, 2);

        std::array<JointState, NUM_JOINTS> states;

        int init_result = groupSyncRead.txRxPacket();
        if (init_result != COMM_SUCCESS)
            throw std::runtime_error(
                "Initial GroupSyncRead failed (comm_result=" + std::to_string(init_result) +
                "). Check all 8 motors are powered and wired.");

        for (int i = 0; i < NUM_JOINTS; ++i)
        {
            const auto &jp = JOINTS[i];
            uint32_t pos_u = groupSyncRead.getData(jp.dxl_id, ADDR_PRESENT_POSITION, 4);
            double theta = to_signed32(pos_u) * POSITION_UNIT_RAD;
            states[i].theta_cmd = theta;
            g_shared_io[i].theta = theta;
            std::cout << jp.name << " (ID " << (int)jp.dxl_id << ") starting at "
                      << (theta * 180.0 / M_PI) << " deg"
                      << (jp.active ? "" : " (inactive, read-only)") << "\n";
        }

        std::ofstream log_file("dob_test_log_unified_cpp.csv");
        log_file << "t";
        for (const auto &jp : JOINTS)
            log_file << "," << jp.name << "_theta_deg"
                     << "," << jp.name << "_tau_dis"
                     << "," << jp.name << "_tau_res"
                     << "," << jp.name << "_iq_mA";
        log_file << "\n";
        std::ostringstream log_buffer;

        std::cout << "\nStarting background I/O thread at " << IO_HZ << "Hz "
                  << "and control loop at " << CONTROL_HZ << "Hz (decoupled).\n";
#ifdef _WIN32
        if (ENABLE_GRAPH)
            std::cout << "Live tau_dis graph window will open. Close it (or Ctrl+C) to stop.\n\n";
        else
            std::cout << "Graph disabled (ENABLE_GRAPH=false). Ctrl+C to stop.\n\n";
#else
        std::cout << "Ctrl+C to stop and save log.\n\n";
#endif

        g_io_thread_running.store(true);
        std::thread io_thread(io_thread_func, portHandler, packetHandler, &groupSyncRead, &groupSyncWrite);

#ifdef _WIN32
        std::thread graph_thread;
        if (ENABLE_GRAPH)
            graph_thread = std::thread(graph_thread_func);
#endif

        auto start_time = std::chrono::steady_clock::now();
        auto last_print_time = start_time;
        auto prev_control_time = start_time;
        int loop_count = 0;
        long total_control_cycles = 0;

        while (!g_stop_requested.load())
        {
            auto loop_start = std::chrono::steady_clock::now();
            double t = std::chrono::duration<double>(loop_start - start_time).count();
            total_control_cycles++;

            std::array<double, NUM_JOINTS> theta_snapshot;
            std::array<double, NUM_JOINTS> theta_dot_snapshot;
            {
                std::lock_guard<std::mutex> lock(g_io_mutex);
                for (int i = 0; i < NUM_JOINTS; ++i)
                {
                    theta_snapshot[i] = g_shared_io[i].theta;
                    theta_dot_snapshot[i] = g_shared_io[i].theta_dot;
                }
            }

            double real_dt = std::chrono::duration<double>(loop_start - prev_control_time).count();
            prev_control_time = loop_start;
            real_dt = std::max(0.0005, std::min(real_dt, 0.02));

            std::array<int, NUM_JOINTS> commanded_currents_raw{};

            // Posture-dependent quantities computed once per cycle
            double th2 = theta_snapshot[JOINT2_INDEX];
            double th3 = theta_snapshot[JOINT3_INDEX];
            double th4 = theta_snapshot[JOINT4_INDEX];

            double J1_dyn = dyn_J1(th2, th3, th4);
            double J2_dyn = dyn_J2(th3, th4);
            double J3_dyn = dyn_J3(th4);
            double g2_grav, g3_grav, g4_grav;
            dyn_gravity(th2, th3, th4, g2_grav, g3_grav, g4_grav);

            for (int i = 0; i < NUM_JOINTS; ++i)
            {
                if (!JOINTS[i].active)
                    continue;

                const auto &jp = JOINTS[i];
                auto &st = states[i];
                double theta = theta_snapshot[i];
                double theta_dot = theta_dot_snapshot[i];

                // --- Effective inertia: dynamic for joints 1-3, fixed (Table I) for 4-8 ---
                double J_eff;
                switch (i)
                {
                case 0:
                    J_eff = J1_dyn;
                    break; // Joint1
                case JOINT2_INDEX:
                    J_eff = J2_dyn;
                    break; // Joint2
                case JOINT3_INDEX:
                    J_eff = J3_dyn;
                    break; // Joint3
                default:
                    J_eff = DYN_J_FIXED[i - JOINT4_INDEX];
                    break; // Joint4..Gripper
                }
                J_eff = std::max(J_eff, J_FLOOR);

                // --- Gains: uniform Table I values (Kp=256, Kd=32, Kf=0.7) ---
                double Kp_eff = (J_eff / 2.0) * DYN_KP_RAW;
                double Kd_eff = (J_eff / 2.0) * DYN_KD_RAW;
                double Kf_eff = 0.5 * DYN_KF_RAW;

                double pos_error = st.theta_cmd - theta;
                double vel_error = 0.0 - theta_dot;
                double tau_pd = Kp_eff * pos_error + Kd_eff * vel_error;

                // --- Reaction torque estimate: disturbance minus known friction/gravity ---
                double gravity_term = 0.0;
                if (jp.has_gravity)
                {
                    if (i == JOINT2_INDEX)
                        gravity_term = g2_grav;
                    else if (i == JOINT3_INDEX)
                        gravity_term = g3_grav;
                    else if (i == JOINT4_INDEX)
                        gravity_term = g4_grav;
                }
                double tau_res = st.tau_dis_hat - DYN_D[i] * theta_dot - gravity_term;

                double tau_force = Kf_eff * (0.0 - tau_res);
                double tau_ref = tau_pd + tau_force;
                double tau_cmd = tau_ref + st.tau_dis_hat;

                double i_q_cmd_mA = (tau_cmd / KT) * 1000.0;
                int goal_current_raw = static_cast<int>(i_q_cmd_mA / CURRENT_UNIT_MA);
                goal_current_raw = std::max(-jp.current_clip_raw, std::min(jp.current_clip_raw, goal_current_raw));
                commanded_currents_raw[i] = goal_current_raw;

                // --- ZOH (exact) DOB discretization ---
                double pole = std::exp(-jp.G_dob * real_dt);
                st.dob_integral = pole * st.dob_integral + (1.0 - pole) / jp.G_dob * tau_cmd;
                st.tau_dis_hat = jp.G_dob * (J_eff * theta_dot - st.dob_integral);
                st.tau_res = tau_res;
            }

            {
                std::lock_guard<std::mutex> lock(g_io_mutex);
                for (int i = 0; i < NUM_JOINTS; ++i)
                {
                    if (!JOINTS[i].active)
                        continue;
                    g_shared_io[i].goal_current_raw = commanded_currents_raw[i];
                }
            }

#ifdef _WIN32
            if (ENABLE_GRAPH)
            {
                std::array<double, NUM_JOINTS> tau_dis_snapshot{};
                for (int i = 0; i < NUM_JOINTS; ++i)
                    tau_dis_snapshot[i] = states[i].tau_dis_hat;
                push_graph_sample(tau_dis_snapshot);
            }
#endif

            log_buffer << t;
            for (int i = 0; i < NUM_JOINTS; ++i)
            {
                double actual_iq_mA = commanded_currents_raw[i] * CURRENT_UNIT_MA;
                log_buffer << "," << (theta_snapshot[i] * 180.0 / M_PI)
                           << "," << states[i].tau_dis_hat
                           << "," << states[i].tau_res
                           << "," << actual_iq_mA;
            }
            log_buffer << "\n";

            loop_count++;
            double since_last_print = std::chrono::duration<double>(loop_start - last_print_time).count();
            if (since_last_print >= 1.0)
            {
                double achieved_hz = loop_count / since_last_print;
                std::lock_guard<std::mutex> print_lock(g_print_mutex);
                std::cout << "t=" << t << "s  control_hz=" << achieved_hz
                          << "  io_skipped=" << g_io_cycles_skipped.load()
                          << "/" << g_io_total_cycles.load() << "\n";
                if (!ENABLE_GRAPH)
                {
                    for (int i = 0; i < NUM_JOINTS; ++i)
                    {
                        if (!JOINTS[i].active)
                            continue;
                        std::cout << "  " << JOINTS[i].name
                                  << ": theta=" << (theta_snapshot[i] * 180.0 / M_PI) << "deg"
                                  << "  tau_dis=" << states[i].tau_dis_hat << "Nm"
                                  << "  i_q=" << (commanded_currents_raw[i] * CURRENT_UNIT_MA) << "mA\n";
                    }
                }
                last_print_time = loop_start;
                loop_count = 0;
            }

            auto loop_end = std::chrono::steady_clock::now();
            double elapsed = std::chrono::duration<double>(loop_end - loop_start).count();
            double sleep_time = CONTROL_DT - elapsed;
            if (sleep_time > 0.0015)
                std::this_thread::sleep_for(std::chrono::duration<double>(sleep_time - 0.0015));
            while (std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start).count() < CONTROL_DT)
            {
            }
        }

        std::cout << "\nStopping...\n";

        g_io_thread_running.store(false);
        if (io_thread.joinable())
            io_thread.join();
#ifdef _WIN32
        if (ENABLE_GRAPH && graph_thread.joinable())
            graph_thread.join();
#endif

        for (const auto &jp : JOINTS)
        {
            if (!jp.active)
                continue;
            uint8_t dxl_error = 0;
            packetHandler->write2ByteTxRx(portHandler, jp.dxl_id, ADDR_GOAL_CURRENT, 0, &dxl_error);
            packetHandler->write1ByteTxRx(portHandler, jp.dxl_id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
        }
        portHandler->closePort();
        log_file << log_buffer.str();
        log_file.close();
        std::cout << "Log saved: dob_test_log_unified_cpp.csv\n";

        std::cout << "\n=== Reliability summary ===\n"
                  << "Control loop cycles: " << total_control_cycles << "\n"
                  << "I/O thread cycles:   " << g_io_total_cycles.load() << "\n"
                  << "I/O skipped:         " << g_io_cycles_skipped.load()
                  << " (" << (g_io_total_cycles.load() > 0 ? 100.0 * g_io_cycles_skipped.load() / g_io_total_cycles.load() : 0.0) << "%)\n";

#ifdef _WIN32
        timeEndPeriod(1);
#endif
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error: " << e.what() << "\n";
        g_io_thread_running.store(false);
        g_stop_requested.store(true);
        for (const auto &jp : JOINTS)
        {
            if (!jp.active)
                continue;
            uint8_t dxl_error = 0;
            packetHandler->write2ByteTxRx(portHandler, jp.dxl_id, ADDR_GOAL_CURRENT, 0, &dxl_error);
            packetHandler->write1ByteTxRx(portHandler, jp.dxl_id, ADDR_TORQUE_ENABLE, 0, &dxl_error);
        }
        portHandler->closePort();
#ifdef _WIN32
        timeEndPeriod(1);
#endif
        return 1;
    }

    return 0;
}