#pragma once

#include <assist/haptics/Haptic.h>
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

    Inverse3() : p_max_force(_init(2.0, "max_force", "Max feedback force applied to the interface")) {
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

private:
    WebSocketClient m_ws;
    nlohmann::json keepalive = {};
    std::string stylus_id;
    Quat m_adjusted_orientation; // used with the calibrate button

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
            auto force = p_force_scale.getValue() * d_force.getValue();
            auto ratio = force.norm() / p_max_force.getValue();
            if(ratio > 1.0)
                force /= ratio;
            keepalive["inverse3"][0]["commands"]["set_cursor_force"]["vector"] = {
                {"x", force[0]},
                {"y", force[1]},
                {"z", force[2]}
            };
        }
        m_ws.send(keepalive.dump());

        if(state.find("wireless_verse_grip") == state.end()
        || state.find("inverse3") == state.end()) return;

        auto & end_effector = d_end_effector.beginEdit();
        auto & rot = end_effector.getOrientation();
        auto & pos = end_effector.getCenter();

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
        rot.fromFrame(front, top, right);
        rot.normalize();

        // static const Quat haptic_to_world(-0.359073, 0.0886366, 0.225016, 0.901431); // magic numbers so up is up, right is right, and so on
        static const Quat haptic_to_world(-0.707107, 0, 0, 0.707107);

// Calibration
        if(state["wireless_verse_grip"][0]["state"]["buttons"]["c"]) {
            m_adjusted_orientation = rot.inverse();
        }

        rot = p_base_orientation.getValue() * m_adjusted_orientation * rot;
        rot.normalize();

// Position
        
        auto p = state["inverse3"][0]["state"]["cursor_position"];
        Vec3d raw_pos = {
            p["x"], p["y"], p["z"]
        };

        raw_pos = m_adjusted_orientation.rotate(raw_pos);

        pos = /*m_adjusted_orientation.rotate*/(p_scale.getValue() * (raw_pos)) + p_base_position.getValue();

        d_end_effector.endEdit();
        ev_step.notify_event();
    }

    void on_close() {
        printf("[Inverse3] websocket has been closed\n");
    }
};

} // namespace assist::asyncneedle
