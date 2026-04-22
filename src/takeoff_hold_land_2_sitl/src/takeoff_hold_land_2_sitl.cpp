#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <thread>

void run_drone(const std::string& ns, float target_altitude_m, uint8_t system_id, int hold_seconds)
{
    std::string prefix = ns.empty() ? "/fmu/" : "/" + ns + "/fmu/";
    auto node = rclcpp::Node::make_shared("takeoff_node_" + (ns.empty() ? "0" : ns));

    auto offboard_pub = node->create_publisher<px4_msgs::msg::OffboardControlMode>(
        prefix + "in/offboard_control_mode", 10);
    auto setpoint_pub = node->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        prefix + "in/trajectory_setpoint", 10);
    auto command_pub = node->create_publisher<px4_msgs::msg::VehicleCommand>(
        prefix + "in/vehicle_command", 10);

    auto send_command = [&](uint16_t command, float param1 = 0.0f, float param2 = 0.0f) {
        px4_msgs::msg::VehicleCommand msg{};
        msg.command = command;
        msg.param1 = param1;
        msg.param2 = param2;
        msg.target_system = system_id;
        msg.target_component = 1;
        msg.source_system = 1;
        msg.source_component = 1;
        msg.from_external = true;
        msg.timestamp = node->now().nanoseconds() / 1000;
        command_pub->publish(msg);
    };

    auto publish_ocm = [&]() {
        px4_msgs::msg::OffboardControlMode ocm{};
        ocm.position = true;
        ocm.timestamp = node->now().nanoseconds() / 1000;
        offboard_pub->publish(ocm);
    };

    auto publish_setpoint = [&](float z) {
        px4_msgs::msg::TrajectorySetpoint sp{};
        sp.position = {0.0f, 0.0f, z};
        sp.yaw = 0.0f;
        sp.timestamp = node->now().nanoseconds() / 1000;
        setpoint_pub->publish(sp);
    };

    enum class State { PREFLIGHT, TAKEOFF, HOLDING, LANDING, DONE };
    State state = State::PREFLIGHT;
    int state_counter = 0;
    float target_z = -target_altitude_m;
    bool running = true;

    // All durations in 100 ms ticks
    const int PREFLIGHT_TICKS  = 10;               // 1 s: stream before arming
    const int TAKEOFF_TICKS    = 150;              // 15 s: time to reach altitude
    const int HOLD_TICKS       = hold_seconds * 10;
    const int LAND_WAIT_TICKS  = 80;               // 8 s: wait for landing to finish

    auto timer = node->create_wall_timer(
        std::chrono::milliseconds(100),
        [&]() {
            publish_ocm();
            state_counter++;

            switch (state) {
                case State::PREFLIGHT:
                    publish_setpoint(target_z);
                    if (state_counter >= PREFLIGHT_TICKS) {
                        send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
                        send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
                        state = State::TAKEOFF;
                        state_counter = 0;
                    }
                    break;

                case State::TAKEOFF:
                    publish_setpoint(target_z);
                    if (state_counter >= TAKEOFF_TICKS) {
                        state = State::HOLDING;
                        state_counter = 0;
                    }
                    break;

                case State::HOLDING:
                    publish_setpoint(target_z);
                    if (state_counter >= HOLD_TICKS) {
                        send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
                        state = State::LANDING;
                        state_counter = 0;
                    }
                    break;

                case State::LANDING:
                    if (state_counter >= LAND_WAIT_TICKS) {
                        send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f);
                        state = State::DONE;
                        state_counter = 0;
                    }
                    break;

                case State::DONE:
                    running = false;
                    break;
            }
        });

    while (rclcpp::ok() && running) {
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);

    std::thread drone0(run_drone, "",       5.0f, 1, 5);
    std::thread drone1(run_drone, "px4_1", 10.0f, 2, 10);

    drone0.join();
    drone1.join();

    rclcpp::shutdown();
    return 0;
}
