#include <memory>
#include <string>
#include <sys/stat.h>
// Gazebo Includes (installed with gz-harmonic)
#include <gz/math/Helpers.hh>
#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/double.pb.h>
#include <gz/msgs/world_control.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/System.hh>
#include <gz/sim/World.hh>
#include <gz/transport/Node.hh>
// ZeroMQ Includes (requires cppzmq installed with libzmq3-dev)
#include <zmq.hpp>

// Corresponds to Python struct.unpack('iI') (int32, uint32)
struct ClockPayload {
    int32_t sec;
    uint32_t nanosec;
};

// Gazebo world plugin (loaded in simulation.yml.erb) stepping the simulation for aas_env.py:
// each ZMQ request is an action, its reply is the simulated time after step_size physics iterations
class ZMQPlugin : public gz::sim::System, public gz::sim::ISystemConfigure, public gz::sim::ISystemPostUpdate {
public:
    ZMQPlugin() : context_(1), socket_(context_, zmq::socket_type::rep) {}

    void Configure(const gz::sim::Entity &entity, const std::shared_ptr<const sdf::Element> &sdf,
                   gz::sim::EntityComponentManager &ecm, gz::sim::EventManager &) override {
        step_size_ = sdf->Get<unsigned int>("step_size"); // Physics iterations per step
        init_size_ = sdf->Get<unsigned int>("init_size"); // Physics iterations to run during reset
        control_service_ = "/world/" + *gz::sim::World(entity).Name(ecm) + "/control";
        publisher_ = node_.Advertise<gz::msgs::Double>("/action");

        const std::string endpoint = sdf->Get<std::string>("endpoint");
        socket_.bind(endpoint);
        chmod(endpoint.substr(6).c_str(), 0777); // Let aas_env.py use the IPC socket (the endpoint without "ipc://") from outside the container
    }

    // Called after every physics iteration and, while Gazebo is paused, every ~1 ms
    void PostUpdate(const gz::sim::UpdateInfo &info, const gz::sim::EntityComponentManager &) override {
        if (info.iterations < last_iteration_) return; // The current step is not over

        // 1. Send Reply
        int timeout_ms = 0;
        if (stepping_) {
            const auto [sec, nanosec] = gz::math::durationToSecNsec(info.simTime);
            const ClockPayload clock{static_cast<int32_t>(sec), static_cast<uint32_t>(nanosec)};
            socket_.send(zmq::buffer(&clock, sizeof(clock)), zmq::send_flags::none);
            stepping_ = false;
            // Hold the physics until the next action: letting Gazebo pause costs ~1 ms per step, because it sleeps 1 ms at a time while paused
            timeout_ms = 100; // After 100 ms (e.g. in --mode step), do let it pause, to keep the GUI responsive
        }

        // 2. Receive Action
        double action;
        socket_.set(zmq::sockopt::rcvtimeo, timeout_ms);
        if (!socket_.recv(zmq::buffer(&action, sizeof(action)))) return;

        // 3. Trigger Step
        gz::msgs::WorldControl req;
        req.set_pause(true); // At the end of the step
        if (action == 9999.0) { // RESET MODE
            req.set_multi_step(init_size_);
        } else { // STEP MODE
            req.set_multi_step(step_size_);
            gz::msgs::Double msg;
            msg.set_data(action);
            publisher_.Publish(msg);
        }
        gz::msgs::Boolean rep;
        bool result;
        node_.Request(control_service_, req, 1000, rep, result);
        last_iteration_ = info.iterations + req.multi_step();
        stepping_ = true;
    }

private:
    zmq::context_t context_;
    zmq::socket_t socket_;

    gz::transport::Node node_;
    gz::transport::Node::Publisher publisher_;
    std::string control_service_;

    unsigned int step_size_;
    unsigned int init_size_;
    uint64_t last_iteration_ = 0; // Of the current step
    bool stepping_ = false; // From an action to its reply
};

GZ_ADD_PLUGIN(ZMQPlugin, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPostUpdate)
