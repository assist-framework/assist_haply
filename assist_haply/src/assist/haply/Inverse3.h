#pragma once

#include <assist/haptics/Haptic.h>
#include <assist/robot/Robot.h>
#include <assist/haply/Inverse3Model.h>
#include <nlohmann/json.hpp>
#include <hv/WebSocketClient.h>
#include <hv/requests.h>

namespace assist::haply {

using namespace hv;

class Inverse3 : public haptics::Haptic, public robot::Robot {
    friend class Inverse3Viewer;

    std::mutex m_sync_data;
    Rigid m_buffered_end_effector;
    std::vector<double> m_buffered_joints;
    Vec3d m_buffered_forces;

public:
    core::Params<bool> p_button1;
    core::Params<bool> p_button2;

    Inverse3() : p_button1(_init(false, "button1", "Button 1 of the VerseGrip stylus (a). True when pressed"))
               , p_button2(_init(false, "button2", "Button 2 of the VerseGrip stylus (b). True when pressed")) {
        reconn_setting_t reconn;
        reconn_setting_init(&reconn);
        reconn.min_delay    = 1000;
        reconn.max_delay    = 5000;
        reconn.delay_policy = 2;
        m_ws.setReconnect(&reconn);

        m_ws.onopen = [&](){ on_open(); };
        m_ws.onmessage = [&](std::string const& msg){ on_message(msg); };
        m_ws.onclose = [&](){ on_close(); };

        m_ws.open("ws://localhost:10001");
    }

    ~Inverse3()
    {
        m_ws.close();
    }

    Quat get_world_base_orientation() const override { return Quat{-0.707107, 0, 0, 0.707107} * p_base_orientation.getValue(); }
    Quat get_world_tool_orientation() const override { return Quat{0, 0.707107, 0, 0.707107} * p_tool_orientation.getValue(); }
    double get_world_scale() const override { return p_scale.getValue() * 20; }
    const Inverse3Model & get_model() const override { return m_model; }

    void on_signal(core::RTEvent*) override {
        std::scoped_lock<std::mutex> lock(m_sync_data);

        auto & joints = d_joints.beginEdit();
        std::swap(joints, m_buffered_joints);
        d_joints.endEdit();

        if(d_force.isConnected())
            m_buffered_forces = d_force.getValue();

        d_end_effector.setValue(m_buffered_end_effector);
    }

private:
    Inverse3Model m_model;
    WebSocketClient m_ws;
    nlohmann::json keepalive = {};
    std::string stylus_id;

    void on_open() {
        printf("[Inverse3] websocket has been opened\n");
    }

    void on_message(std::string const& msg) {
        try {
            auto state = nlohmann::json::parse(msg);
            if (keepalive.is_null()) {
                auto device_id = state["inverse3"][0]["device_id"];
                keepalive = {{"inverse3", nlohmann::json::array({{
                    {"device_id", device_id},
                    {"commands", {
                        {"set_cursor_force", {{"vector", {{"x", 0}, {"y", 0}, {"z", 0}}}}}
                    }}
                }})}};

                m_ws.send(keepalive.dump());
                return;
            } else if(d_force.isConnected()) {
                std::scoped_lock<std::mutex> lock(m_sync_data);
                Vec3d force = m_buffered_forces;
                transform_force(force);

                keepalive["inverse3"][0]["commands"]["set_cursor_force"]["vector"] = {
                    {"x", force[0]},
                    {"y", force[1]},
                    {"z", force[2]}
                };
            }
            m_ws.send(keepalive.dump());

            if(state.find("wireless_verse_grip") == state.end()
            || state.find("inverse3") == state.end()) return;

    // Orientation
            auto d = state["wireless_verse_grip"][0]["state"]["orientation"];
            Quat rotation;
            if(!d.empty()) {
                rotation = {
                    d["x"], d["y"], d["z"], d["w"]
                };
            }

            auto front = rotation.rotate( Vec3d(0, 1, 0) );
            auto top = rotation.rotate( Vec3d(0, 0, 1) );
            auto right = rotation.rotate( Vec3d(1, 0, 0) );
            rotation.fromFrame(front, top, right);

            auto buttons = state["wireless_verse_grip"][0]["state"]["buttons"];   // absent without a stylus
            if (buttons.is_object()) {
                p_button1.setValue(buttons.value("a", false));
                p_button2.setValue(buttons.value("b", false));
            }

    // Position
            auto p = state["inverse3"][0]["state"]["cursor_position"];
            Vec3d raw_pos = {
                p["x"], p["y"], p["z"]
            };

            std::scoped_lock<std::mutex> lock(m_sync_data);
            transform_end_effector(m_buffered_end_effector, raw_pos, rotation);

            auto a = state["inverse3"][0]["state"]["angular_position"];   // angles of the model (rad) from the raw ones (deg)
        
            m_buffered_joints = Inverse3Model::thetas(a.value("a0", 0.0), a.value("a1", 0.0), a.value("a2", 0.0));
        } catch(nlohmann::json::exception const& e) {
            std::cerr << "[Inverse3] Verify device connection :\n   " << e.what() << "\n";
        }
    }

    void on_close() {
        printf("[Inverse3] websocket has been closed\n");
    }

    
};

} // namespace assist::asyncneedle
