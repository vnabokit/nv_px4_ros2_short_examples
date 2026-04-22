#include <rclcpp/rclcpp.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/trajectory_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <px4_msgs/msg/vehicle_local_position.hpp>
#include <thread>
#include <cmath>
#include <vector>

static constexpr float PI      = M_PI;
static constexpr float NORTH   = 0.0f;
static constexpr float WEST    = -PI / 2.0f;
static constexpr float POS_TOL = 0.3f;   // metres
static constexpr float YAW_TOL = 0.1f;   // radians (~6 deg)

struct Waypoint { float x, y, z, yaw; };

void run_drone(const std::string& ns, uint8_t system_id, const std::vector<Waypoint>& waypoints)
{
    std::string prefix = ns.empty() ? "/fmu/" : "/" + ns + "/fmu/";
    auto node = rclcpp::Node::make_shared("traject_node_" + (ns.empty() ? "0" : ns));

    auto offboard_pub = node->create_publisher<px4_msgs::msg::OffboardControlMode>(
        prefix + "in/offboard_control_mode", 10);
    auto setpoint_pub = node->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
        prefix + "in/trajectory_setpoint", 10);
    auto command_pub = node->create_publisher<px4_msgs::msg::VehicleCommand>(
        prefix + "in/vehicle_command", 10);

    float cur_x = 0.0f, cur_y = 0.0f, cur_z = 0.0f, cur_yaw = NAN;

    // PX4 v1.15+ publishes this topic with a _v1 suffix
    auto pos_sub = node->create_subscription<px4_msgs::msg::VehicleLocalPosition>(
        prefix + "out/vehicle_local_position_v1",
        rclcpp::SensorDataQoS(),  // BEST_EFFORT to match PX4 publisher
        [&](const px4_msgs::msg::VehicleLocalPosition::SharedPtr msg) {
            cur_x   = msg->x;
            cur_y   = msg->y;
            cur_z   = msg->z;
            cur_yaw = msg->heading;
        });

    auto send_command = [&](uint16_t command, float param1 = 0.0f, float param2 = 0.0f) {
        px4_msgs::msg::VehicleCommand msg{};
        msg.command        = command;
        msg.param1         = param1;
        msg.param2         = param2;
        msg.target_system  = system_id;
        msg.target_component = 1;
        msg.source_system  = 1;
        msg.source_component = 1;
        msg.from_external  = true;
        msg.timestamp      = node->now().nanoseconds() / 1000;
        command_pub->publish(msg);
    };

    auto publish_ocm = [&]() {
        px4_msgs::msg::OffboardControlMode ocm{};
        ocm.position  = true;
        ocm.timestamp = node->now().nanoseconds() / 1000;
        offboard_pub->publish(ocm);
    };

    auto publish_setpoint = [&](const Waypoint& wp) {
        px4_msgs::msg::TrajectorySetpoint sp{};
        sp.position  = {wp.x, wp.y, wp.z};
        sp.yaw       = wp.yaw;
        sp.timestamp = node->now().nanoseconds() / 1000;
        setpoint_pub->publish(sp);
    };

    // Returns true when position and yaw are both within tolerance of wp.
    auto at_waypoint = [&](const Waypoint& wp) -> bool {
        if (std::isnan(cur_yaw)) return false;
        float dx = cur_x - wp.x, dy = cur_y - wp.y, dz = cur_z - wp.z;
        float dist = std::sqrt(dx*dx + dy*dy + dz*dz);
        float yaw_err = std::fabs(cur_yaw - wp.yaw);
        if (yaw_err > PI) yaw_err = 2.0f * PI - yaw_err;
        return dist < POS_TOL && yaw_err < YAW_TOL;
    };

    enum class State { PREFLIGHT, FLYING, LANDING, DONE };
    State state       = State::PREFLIGHT;
    int   tick        = 0;
    size_t wp_idx     = 0;
    bool  running     = true;

    const int PREFLIGHT_TICKS = 10;   // 1 s: stream before arming
    const int LAND_WAIT_TICKS = 80;   // 8 s: wait for landing to finish

    auto timer = node->create_wall_timer(
        std::chrono::milliseconds(100),
        [&]() {
            publish_ocm();
            tick++;

            switch (state) {
                case State::PREFLIGHT:
                    publish_setpoint(waypoints[0]);
                    if (tick >= PREFLIGHT_TICKS) {
                        send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
                        send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
                        state = State::FLYING;
                        tick  = 0;
                    }
                    break;

                case State::FLYING:
                    publish_setpoint(waypoints[wp_idx]);
                    if (at_waypoint(waypoints[wp_idx])) {
                        if (wp_idx + 1 < waypoints.size()) {
                            ++wp_idx;
                        } else {
                            send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_NAV_LAND);
                            state = State::LANDING;
                            tick  = 0;
                        }
                    }
                    break;

                case State::LANDING:
                    if (tick >= LAND_WAIT_TICKS) {
                        send_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.0f);
                        state = State::DONE;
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

    // Drone 0 at z=-2 m:
    //   takeoff → rotate left 90° (face West) → fly 3 m West → rotate right 90° (face North) → fly 2 m North → land
    const std::vector<Waypoint> wp0 = {
        { 0.0f,  0.0f, -2.0f, NORTH },  // takeoff, face North
        { 0.0f,  0.0f, -2.0f, WEST  },  // rotate left 90°
        { 0.0f, -3.0f, -2.0f, WEST  },  // fly 3 m West
        { 0.0f, -3.0f, -2.0f, NORTH },  // rotate right 90°
        { 2.0f, -3.0f, -2.0f, NORTH },  // fly 2 m North
    };

    // Drone 1 at z=-4 m (altitude separation prevents collision):
    //   takeoff → fly 2 m North → rotate left 90° (face West) → fly 3 m West → land
    const std::vector<Waypoint> wp1 = {
        { 0.0f,  0.0f, -4.0f, NORTH },  // takeoff, face North
        { 2.0f,  0.0f, -4.0f, NORTH },  // fly 2 m North
        { 2.0f,  0.0f, -4.0f, WEST  },  // rotate left 90°
        { 2.0f, -3.0f, -4.0f, WEST  },  // fly 3 m West
    };

    std::thread drone0(run_drone, "",       1, wp0);
    std::thread drone1(run_drone, "px4_1", 2, wp1);

    drone0.join();
    drone1.join();

    rclcpp::shutdown();
    return 0;
}
