#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cstdlib>
#include <filesystem>
#include <sstream>
#include <string>

class ResultPlotter : public rclcpp::Node
{
public:
  explicit ResultPlotter(const rclcpp::NodeOptions & options)
  : Node("result_plotter", options)
  {
    const std::string share_dir =
      ament_index_cpp::get_package_share_directory("wall_climbing_robot_sim");

    const auto default_script = (std::filesystem::path(share_dir) / "scripts" / "plot_results.py").string();
    const auto default_data = (std::filesystem::path(share_dir) / "data").string();
    const auto default_results = (std::filesystem::path(share_dir) / "results").string();

    script_path_ = declare_parameter<std::string>("script_path", default_script);
    data_dir_ = declare_parameter<std::string>("data_dir", default_data);
    results_dir_ = declare_parameter<std::string>("results_dir", default_results);

    run_plot_script();
  }

private:
  void run_plot_script()
  {
    const std::string command = build_command();
    RCLCPP_INFO(get_logger(), "Executing: %s", command.c_str());
    const int return_code = std::system(command.c_str());
    if (return_code == 0) {
      RCLCPP_INFO(get_logger(), "Result figures generated successfully.");
    } else {
      RCLCPP_ERROR(get_logger(), "plot_results.py failed with code %d", return_code);
    }
    rclcpp::shutdown();
  }

  std::string build_command() const
  {
    std::ostringstream command;
    command
      << "python3 \"" << script_path_ << "\""
      << " --data-dir \"" << data_dir_ << "\""
      << " --results-dir \"" << results_dir_ << "\"";
    return command.str();
  }

  std::string script_path_;
  std::string data_dir_;
  std::string results_dir_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ResultPlotter>(rclcpp::NodeOptions());
  (void)node;
  return 0;
}
