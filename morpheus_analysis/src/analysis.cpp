// ---------------------------------------------------------------------------
// Morpheus2: ROS2 control and feedback for manual teleoperation research
// Copyright (C) 2026 Brian Huo
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
// ---------------------------------------------------------------------------

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace fs = std::filesystem;

class AnalysisNode : public rclcpp::Node
{
public:
  AnalysisNode() : Node("analysis_node")
  {
    const char * home_env = std::getenv("HOME");
    std::string default_dir = fs::exists("/root/ros2_ws")
      ? "/root/ros2_ws/data"
      : (home_env ? std::string(home_env) + "/morpheus_data" : ".");
    this->declare_parameter("data_dir", default_dir);
    this->declare_parameter("filename", std::string(""));
    data_dir_ = this->get_parameter("data_dir").as_string();
  }

  bool read(const std::string& input_path_or_name)
  {
    headers_.clear();
    rows_.clear();

    fs::path path(input_path_or_name);
    if (!fs::exists(path))
    {
      fs::path with_ext = path;
      if (with_ext.extension() != ".csv")
      {
        with_ext += ".csv";
      }
      if (fs::exists(with_ext))
      {
        path = with_ext;
      }
      else if (!path.is_absolute())
      {
        path = fs::path(data_dir_) / with_ext;
      }
    }

    input_path_ = path;
    RCLCPP_INFO(this->get_logger(), "Reading CSV file: %s", input_path_.c_str());

    std::ifstream ifile(input_path_);
    if (!ifile.is_open())
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to open input CSV file: %s", input_path_.c_str());
      return false;
    }

    std::string header_line;
    if (!std::getline(ifile, header_line))
    {
      RCLCPP_ERROR(this->get_logger(), "CSV file is empty: %s", input_path_.c_str());
      return false;
    }
    headers_ = lineToCells(header_line);

    std::string line;
    while (std::getline(ifile, line))
    {
      if (line.empty())
      {
        continue;
      }
      rows_.push_back(lineToCells(line));
    }

    RCLCPP_INFO(this->get_logger(), "Loaded %zu data rows across %zu columns.",
                rows_.size(), headers_.size());
    return true;
  }

  bool analyze()
  {
    if (headers_.empty())
    {
      RCLCPP_WARN(this->get_logger(), "No CSV headers loaded; skipping analysis.");
      return false;
    }

    fs::path out_dir = input_path_.parent_path().empty() ? fs::path(".") : input_path_.parent_path();
    std::string out_name = "analyze_" + input_path_.filename().string();
    fs::path out_path = out_dir / out_name;

    std::ofstream ofile(out_path);
    if (!ofile.is_open())
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to open output CSV file: %s", out_path.c_str());
      return false;
    }

    double t_start = 0.0;
    double t_end = 0.0;
    bool has_timestamps = false;
    if (!headers_.empty() && headers_[0] == "timestamp" && !rows_.empty())
    {
      bool found_start = false;
      for (const auto& row : rows_)
      {
        if (!row.empty() && !row.front().empty())
        {
          try
          {
            const double ts = std::stod(row.front());
            if (!found_start)
            {
              t_start = ts;
              found_start = true;
            }
            t_end = ts;
            has_timestamps = true;
          }
          catch (const std::exception&)
          {
          }
        }
      }
    }

    ofile << "metric,value\n";
    ofile << "source_file," << input_path_.filename().string() << "\n";
    ofile << "row_count," << rows_.size() << "\n";
    ofile << "column_count," << headers_.size() << "\n";
    if (has_timestamps)
    {
      ofile << "duration_sec," << (t_end - t_start) << "\n";
    }

    ofile << "\ncolumn,non_empty_rows\n";
    for (std::size_t col = 0; col < headers_.size(); ++col)
    {
      std::size_t non_empty = 0;
      for (const auto& row : rows_)
      {
        if (col < row.size() && !row[col].empty())
        {
          ++non_empty;
        }
      }
      ofile << headers_[col] << "," << non_empty << "\n";
    }

    RCLCPP_INFO(this->get_logger(), "Wrote analysis summary to %s", out_path.c_str());
    return true;
  }

  static std::vector<std::string> lineToCells(const std::string& line)
  {
    std::vector<std::string> result;
    std::string cell;
    bool in_quotes = false;
    for (std::size_t i = 0; i < line.size(); ++i)
    {
      char c = line[i];
      if (c == '"')
      {
        if (in_quotes && i + 1 < line.size() && line[i + 1] == '"')
        {
          cell.push_back('"');
          ++i;
        }
        else
        {
          in_quotes = !in_quotes;
        }
      }
      else if (c == ',' && !in_quotes)
      {
        if (!cell.empty() && cell.back() == '\r')
        {
          cell.pop_back();
        }
        result.push_back(cell);
        cell.clear();
      }
      else
      {
        cell.push_back(c);
      }
    }
    if (!cell.empty() && cell.back() == '\r')
    {
      cell.pop_back();
    }
    result.push_back(cell);
    return result;
  }

private:
  std::string data_dir_;
  fs::path input_path_;
  std::vector<std::string> headers_;
  std::vector<std::vector<std::string>> rows_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto analysis_node = std::make_shared<AnalysisNode>();

  std::string param_filename = analysis_node->get_parameter("filename").as_string();
  if (argc <= 1 && param_filename.empty())
  {
    RCLCPP_INFO(analysis_node->get_logger(),
                "No CSV filename provided via CLI args or 'filename' parameter.");
  }
  else
  {
    if (!param_filename.empty())
    {
      if (analysis_node->read(param_filename))
      {
        analysis_node->analyze();
      }
    }
    for (int i = 1; i < argc; ++i)
    {
      std::string arg(argv[i]);
      if (arg == "--ros-args")
      {
        break;
      }
      if (analysis_node->read(arg))
      {
        analysis_node->analyze();
      }
    }
  }

  rclcpp::shutdown();
  return 0;
}
