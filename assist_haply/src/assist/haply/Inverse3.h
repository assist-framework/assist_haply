#pragma once

#include <assist/haptics/Haptic.h>
#include <assist/haply/Inverse3Model.h>
#include <nlohmann/json.hpp>
#include <hv/WebSocketClient.h>
#include <hv/requests.h>

namespace assist::haply {

using namespace hv;

class Inverse3 
    : public virtual haptics::Haptic {
    friend class Inverse3Viewer;

public:
        core::Params<double> p_max_force;
        core::Params<bool> p_button1;
        core::Params<bool> p_button2;

    Inverse3() : p_max_force(_init(2.0, "max_force", "Max feedback force applied to the interface"))
               , p_button1(_init(false, "button1", "Button 1 of the VerseGrip stylus (a). True when pressed"))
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

    double get_world_scale() const override { return p_scale.getValue() * 20; }
    

private:
    WebSocketClient m_ws;
    nlohmann::json keepalive = {};
    std::string stylus_id;
    inline static const Quat world_to_simu = {-0.707107, 0, 0, 0.707107};

    void on_open() {
        printf("[Inverse3] websocket has been opened\n");
    }

    void on_message(std::string const& msg) {
        while(m_pause_required.load()) {
            m_pause_granted = true;
            m_pause_granted.notify_all();
            m_pause_required.wait(true);
            m_pause_granted = false;
        }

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
            auto force = world_to_simu.inverseRotate(d_force.getValue());
            get_real_force(force);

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
        Quat raw_rot;
        if(!d.empty()) {
            raw_rot = {
                d["x"], d["y"], d["z"], d["w"]
            };
        }

        auto front = raw_rot.rotate( Vec3d(0, 1, 0) );
        auto top = raw_rot.rotate( Vec3d(0, 0, 1) );
        auto right = raw_rot.rotate( Vec3d(1, 0, 0) );
        raw_rot.fromFrame(front, top, right);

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

        set_local_end_effector(world_to_simu.rotate(raw_pos), world_to_simu * raw_rot);

        auto a = state["inverse3"][0]["state"]["angular_position"];   // angles of the model (rad) from the raw ones (deg)
        auto & joints = d_joints.beginEdit();
        joints = Inverse3Model::thetas(a.value("a0", 0.0), a.value("a1", 0.0), a.value("a2", 0.0));
        d_joints.endEdit();


        ev_step.notify_event(get_dt());
    }

    void on_close() {
        printf("[Inverse3] websocket has been closed\n");
    }
};

} // namespace assist::asyncneedle
