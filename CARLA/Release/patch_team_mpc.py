"""Apply ASURT's restart-only tuning instrumentation to the pinned upstream source."""
import subprocess
import sys
from pathlib import Path

REVISION = "90747f53b467f17886aeb0dbc4749a6b9d830b65"

def patch(root):
    if subprocess.check_output(["git", "-C", str(root), "rev-parse", "HEAD"], text=True).strip() != REVISION:
        raise ValueError("Unexpected MPC source revision")
    src = root / "src/mpc_controller/src"
    def replace(path, old, new):
        path = src / path
        text = path.read_text(encoding="utf-8")
        if text.count(old) != 1:
            raise ValueError(f"Unexpected source in {path}: {old}")
        path.write_text(text.replace(old, new), encoding="utf-8")
    replace("MPC/mpc.h", "const double                        lateral_error; // Perpendicular distance to track [m]",
            "const double                        lateral_error; // Perpendicular distance to track [m]\n    int solver_status;\n    int failed_sqp_iterations;")
    replace("MPC/mpc.cpp", "time_mpc, lat_err };", "time_mpc, lat_err, solver_status, n_no_solves_sqp_ };")
    replace("controller/mpc_controller_node.h", "#include <string>",
            "#include <string>\n#include <functional>\n#include <std_msgs/msg/string.hpp>")
    replace("controller/mpc_controller_node.h", "rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr predicted_path_pub_;",
            """rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr predicted_path_pub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr preview_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr accepted_reference_pub_;
    std::function<void(const char*, double, double, int, int)> tuning_publish_;""")
    replace("controller/mpc_controller_node.cpp", "#include <sys/stat.h>", "#include <sys/stat.h>\n#include <unistd.h>\n#include <stdexcept>")
    replace("controller/mpc_controller_node.cpp", 'declare_parameter("costs_path",  cfg_dir + "cost.json");',
            'declare_parameter("costs_path",  cfg_dir + "cost.json");\n    declare_parameter("asurt_tuning_revision", std::string("unmanaged"));')
    replace("controller/mpc_controller_node.cpp", "    // ─── MPC SOLVER",
            """    // The launcher supplies an immutable, validated startup cost snapshot.
    const auto active_cost = loadJson(get_parameter("costs_path").as_string(), get_logger());
    if (!active_cost.is_object() || active_cost.empty()) {
        throw std::runtime_error("Invalid MPC startup cost snapshot");
    }
    const auto tuning_revision = get_parameter("asurt_tuning_revision").as_string();

    // ─── MPC SOLVER""")
    replace("controller/mpc_controller_node.cpp", "    // ─── SUBSCRIBERS",
            """    preview_pub_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
        "/mpc/command_preview", rclcpp::QoS(10));
    accepted_reference_pub_ = create_publisher<nav_msgs::msg::Path>("/mpc/reference_path", rclcpp::QoS(10));
    auto tuning_pub = create_publisher<std_msgs::msg::String>("/mpc/tuning_state", rclcpp::QoS(10));
    tuning_publish_ = [this, tuning_pub, active_cost, tuning_revision](
            const char* status, double time_ms, double error, int solver_status, int failed_sqp) {
        json data = {{"schema", 1}, {"controller", "asurt-team-mpc-90747f53"},
            {"revision", tuning_revision}, {"pid", getpid()}, {"stamp_ns", now().nanoseconds()},
            {"cost", active_cost}, {"status", status}, {"solve_ms", time_ms},
            {"cross_track_error_m", error}, {"solver_status", solver_status},
            {"failed_sqp_iterations", failed_sqp}};
        std_msgs::msg::String message;
        message.data = data.dump();
        tuning_pub->publish(message);
    };

    // ─── SUBSCRIBERS""")
    replace("controller/mpc_controller_node.cpp", "    if (!autonomous_mode_) {",
            '    if (!autonomous_mode_) {\n        tuning_publish_("manual", NAN, NAN, -1, -1);')
    replace("controller/mpc_controller_node.cpp", "    if (!has_reference_path_) {",
            '    if (!has_reference_path_) {\n        tuning_publish_("waiting_reference", NAN, NAN, -1, -1);')
    replace("controller/mpc_controller_node.cpp", "    reference_path_     = *msg;",
            "    reference_path_     = *msg;\n    accepted_reference_pub_->publish(reference_path_);")
    replace("controller/mpc_controller_node.cpp", "        publishPredictedPath(result);",
            """        publishPredictedPath(result);
        tuning_publish_(result.solver_status == 0 && result.failed_sqp_iterations == 0
                            ? "solved" : "solver_degraded",
                        result.time_total * 1000.0, result.lateral_error,
                        result.solver_status, result.failed_sqp_iterations);""")
    replace("controller/mpc_controller_node.cpp", '        RCLCPP_ERROR(get_logger(), "MPC solve error: %s", e.what());',
            '        tuning_publish_("exception", NAN, NAN, -1, -1);\n        RCLCPP_ERROR(get_logger(), "MPC solve error: %s", e.what());')
    replace("controller/mpc_controller_node.cpp", "    ackermann_cmd_pub_->publish(cmd);",
            "    ackermann_cmd_pub_->publish(cmd);\n    preview_pub_->publish(cmd);")

if __name__ == "__main__":
    patch(Path(sys.argv[1]))
