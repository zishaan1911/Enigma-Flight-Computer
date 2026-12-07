#include "enigma/board_spec.hpp"
#include "enigma/flight_computer.hpp"
#include "enigma/sim/rocket_sim.hpp"
#include "enigma/sim/sitl_hal.hpp"
#include "enigma/viewer/hud.hpp"
#include "enigma/viewer/renderer.hpp"

#include <GLFW/glfw3.h>
#include <algorithm>
#include <cstdio>
#include <iostream>
#include <string>

namespace {

struct AppState {
    enigma::viewer::CameraState cam;
    enigma::viewer::RenderOptions opt;
    bool dragging{false};
    double last_x{0.0}, last_y{0.0};
    bool trigger_launch{false};
    bool trigger_reset{false};
};

void mouse_button_cb(GLFWwindow* win, int button, int action, int /*mods*/) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(win));
    if (button == GLFW_MOUSE_BUTTON_LEFT) {
        app->dragging = (action == GLFW_PRESS);
        glfwGetCursorPos(win, &app->last_x, &app->last_y);
    }
}

void cursor_pos_cb(GLFWwindow* win, double xpos, double ypos) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(win));
    if (app->dragging) {
        app->cam.yaw_deg += static_cast<float>(xpos - app->last_x) * 0.45f;
        app->cam.pitch_deg = std::clamp(app->cam.pitch_deg + static_cast<float>(ypos - app->last_y) * 0.45f, -89.0f, 89.0f);
        app->last_x = xpos;
        app->last_y = ypos;
    }
}

void scroll_cb(GLFWwindow* win, double /*xoff*/, double yoff) {
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(win));
    app->cam.distance_mm = std::clamp(app->cam.distance_mm - static_cast<float>(yoff) * 8.0f, 32.0f, 260.0f);
}

void key_cb(GLFWwindow* win, int key, int /*scancode*/, int action, int /*mods*/) {
    if (action != GLFW_PRESS) return;
    auto* app = static_cast<AppState*>(glfwGetWindowUserPointer(win));
    switch (key) {
        case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(win, GLFW_TRUE); break;
        case GLFW_KEY_X: app->opt.xray_pcb = !app->opt.xray_pcb; break;
        case GLFW_KEY_I: app->opt.show_inner_planes = !app->opt.show_inner_planes; break;
        case GLFW_KEY_T: app->cam.yaw_deg = 0.0f; app->cam.pitch_deg = 0.0f; break;
        case GLFW_KEY_B: app->cam.yaw_deg = 0.0f; app->cam.pitch_deg = 180.0f; break;
        case GLFW_KEY_A: app->opt.animate_flight_attitude = !app->opt.animate_flight_attitude; break;
        case GLFW_KEY_SPACE: app->trigger_launch = true; break;
        case GLFW_KEY_R: app->trigger_reset = true; break;
        default: break;
    }
}

} // namespace

int main(int argc, char** argv) {
    bool smoke_test = (argc > 1 && std::string(argv[1]) == "--smoke-test");

    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW\n";
        return 1;
    }

    GLFWwindow* window = glfwCreateWindow(1280, 800, "Enigma-01 | 1:1 3D PCB & Live Flight Telemetry", nullptr, nullptr);
    if (!window) {
        glfwTerminate();
        std::cerr << "Failed to create GLFW window\n";
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    AppState app;
    glfwSetWindowUserPointer(window, &app);
    glfwSetMouseButtonCallback(window, mouse_button_cb);
    glfwSetCursorPosCallback(window, cursor_pos_cb);
    glfwSetScrollCallback(window, scroll_cb);
    glfwSetKeyCallback(window, key_cb);

    auto board = enigma::hw::build_enigma01_board();
    enigma::viewer::PcbRenderer renderer(board);
    enigma::viewer::TelemetryHud hud;

    enigma::sim::RocketSim sim;
    enigma::sim::SitlHal hal(sim);
    enigma::FlightComputer fc(hal);
    hal.set_hw_arm_switch(true);
    fc.init();
    fc.arm(true);

    std::cout << "[Enigma-01 Viewer Controls]\n"
              << "  Mouse Drag / Scroll : Orbit & Zoom 1:1 3D PCB\n"
              << "  [Space] : Ignite 38mm J350W SITL Flight\n"
              << "  [R]     : Reset Flight\n"
              << "  [X]     : Toggle 4-Layer PCB X-Ray\n"
              << "  [I]     : Toggle Inner GND/PWR Copper Planes\n"
              << "  [T]/[B] : Top / Bottom View\n"
              << "  [A]     : Toggle Live AHRS Attitude Animation\n";

    int frame_count = 0;
    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();

        if (app.trigger_launch) {
            app.trigger_launch = false;
            sim.ignite();
            app.opt.animate_flight_attitude = true;
        }
        if (app.trigger_reset) {
            app.trigger_reset = false;
            sim.reset();
            fc.init();
            fc.arm(true);
            hud.clear_history();
        }

        // Advance flight computer at 200 Hz (4x 5ms steps per 60 Hz frame -> 1.2x smooth real-time)
        for (int i = 0; i < 4; ++i) {
            hal.advance_us(5000ULL);
            fc.step();
        }

        auto snap = fc.snapshot();
        if (frame_count % 3 == 0) hud.push_altitude(snap.altitude_agl_m);

        // Live telemetry in window title bar
        char title[256];
        std::snprintf(title, sizeof(title),
                      "Enigma-01 [28x85mm 4L] | %s | Alt: %.1fm (Max %.0fm) | Vel: %.1fm/s | Vbat: %.2fV | LoRa 868MHz TX: %u%s",
                      enigma::core::flight_state_name(snap.state),
                      snap.altitude_agl_m, snap.max_altitude_m, snap.velocity_mps,
                      snap.vbat_v, snap.lora_tx_count,
                      app.opt.xray_pcb ? " [X-RAY]" : "");
        glfwSetWindowTitle(window, title);

        std::array<bool, 4> leds{
            hal.led_state(enigma::hal::LedId::Power),
            hal.led_state(enigma::hal::LedId::Armed),
            hal.led_state(enigma::hal::LedId::Gps),
            hal.led_state(enigma::hal::LedId::Tx)
        };
        std::array<bool, 4> pyro_fire{
            hal.pyro_gate_state(0), hal.pyro_gate_state(1),
            hal.pyro_gate_state(2), hal.pyro_gate_state(3)
        };

        int fb_w = 0, fb_h = 0;
        glfwGetFramebufferSize(window, &fb_w, &fb_h);
        renderer.render(fb_w, fb_h, app.cam, app.opt, snap, leds, pyro_fire);
        hud.render(fb_w, fb_h, snap, app.opt.xray_pcb);

        glfwSwapBuffers(window);
        ++frame_count;
        if (smoke_test && frame_count >= 5) break;
    }

    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
