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

// Standard Library Imports
#include <algorithm>
#include <atomic>
#include <chrono>
#include <mutex>
#include <sstream>
#include <thread>
// ROS Imports
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rclcpp_components/register_node_macro.hpp>
// ROS Messages
#include <moveit_msgs/msg/move_it_error_codes.hpp>
// Moveit
#include <moveit/move_group_interface/move_group_interface.hpp>
// ROS2 Control
#include <controller_manager_msgs/srv/list_controllers.hpp>
#include <controller_manager_msgs/srv/switch_controller.hpp>
#include <controller_manager_msgs/msg/controller_state.hpp>
// Universal Robots Driver
// #include <ur_msgs/action/follow_joint_trajectory_until.hpp>
// Local Imports
#include "morpheus_msgs/action/move_to_named_target.hpp"
#include "morpheus_trajectory/visibility_control.hpp"

namespace morpheus_trajectory
{
class MoveToNamedTargetActionServer : public rclcpp::Node
{
public:
    // Set aliases for readability
    using Action = morpheus_msgs::action::MoveToNamedTarget;
    using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
    using ListControllers = controller_manager_msgs::srv::ListControllers;
    using SwitchController = controller_manager_msgs::srv::SwitchController;
    using ControllerState = controller_manager_msgs::msg::ControllerState;

    // Move group names
    std::string arm_group_;

    // Controller names
    std::vector<std::string> conflicting_controllers_;
    std::string trajectory_controller_;

    // Controller service clients
    rclcpp::Client<ListControllers>::SharedPtr list_controllers_client_;
    rclcpp::Client<SwitchController>::SharedPtr switch_controller_client_;

    // Interfaces
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_interface_;
    moveit::planning_interface::MoveGroupInterface::Plan plan_;
    std::mutex execute_mutex_;
    std::atomic<bool> goal_active_{false};

    // Action server
    rclcpp_action::Server<Action>::SharedPtr action_server_;
    
    MORPHEUS_TRAJECTORY_PUBLIC
    explicit MoveToNamedTargetActionServer(const rclcpp::NodeOptions & options = rclcpp::NodeOptions()) 
        : Node("move_to_named_target_action_server", options)
    {
        // Use placeholders namespace to shorten calls to _1, _2 in callback bindings
        using namespace std::placeholders;

        // Declare parameters
        this->declare_parameter("arm_group", "arm");
        this->declare_parameter("trajectory_controller", "scaled_joint_trajectory_controller");

        // Get arm group from ros server, if possible
        arm_group_ = this->get_parameter("arm_group").as_string();
        trajectory_controller_ = this->get_parameter("trajectory_controller").as_string();
        conflicting_controllers_ = {};

        // Initialize controller service clients (relative names respect PushRosNamespace)
        list_controllers_client_ = 
            this->create_client<ListControllers>("controller_manager/list_controllers");
        switch_controller_client_ = 
            this->create_client<SwitchController>("controller_manager/switch_controller");
        
        // Lazily initialized in initialize() or on first goal so component loading works safely
        move_group_interface_ = nullptr;
        plan_ = moveit::planning_interface::MoveGroupInterface::Plan();

        // Initialize the action server so targets can be received
        action_server_ = rclcpp_action::create_server<Action>(
            this,
            "move_to_named_target",
            std::bind(&MoveToNamedTargetActionServer::handle_goal, this, _1, _2),
            std::bind(&MoveToNamedTargetActionServer::handle_cancel, this, _1),
            std::bind(&MoveToNamedTargetActionServer::handle_accepted, this, _1));
    }

    ~MoveToNamedTargetActionServer() override
    {
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> mgi;
        {
            std::lock_guard<std::mutex> lock(mgi_init_mutex_);
            mgi = move_group_interface_;
        }
        if (mgi)
        {
            mgi->stop();
        }
        if (execute_thread_.joinable())
        {
            execute_thread_.join();
        }
    }

    std::shared_ptr<rclcpp::Node> initialize()
    {
        ensure_move_group_interface();
        return shared_from_this();
    }

private:
    std::mutex mgi_init_mutex_;
    std::thread execute_thread_;
    bool activated_trajectory_controller_{false};

    bool ensure_move_group_interface()
    {
        std::lock_guard<std::mutex> lock(mgi_init_mutex_);
        if (!move_group_interface_)
        {
            try
            {
                move_group_interface_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
                    shared_from_this(), arm_group_);
                RCLCPP_INFO(this->get_logger(), "Move group interface initialized");
            }
            catch (const std::exception & e)
            {
                RCLCPP_ERROR(
                    this->get_logger(), "Failed to initialize MoveGroupInterface: %s", e.what());
                move_group_interface_.reset();
            }
        }
        return static_cast<bool>(move_group_interface_);
    }

    // Declare functions needed to switch controllers
    // Get the list of controllers from the controller manager
    std::vector<ControllerState> get_controllers_list()
    {
        if (!list_controllers_client_->wait_for_service(std::chrono::seconds(2)))
        {
            RCLCPP_WARN(this->get_logger(), "list_controllers service unavailable");
            return {};
        }
        auto request = std::make_shared<ListControllers::Request>();
        auto result_future = list_controllers_client_->async_send_request(request);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
        {
            if (result_future.wait_for(std::chrono::milliseconds(50)) == std::future_status::ready) 
            {
                return result_future.get()->controller;
            }
        }
        RCLCPP_WARN(this->get_logger(), "Timed out or shut down waiting for list_controllers");
        return {};
    }

    // Switch controllers
    bool switch_controller(
        std::vector<std::string> activate_controllers = {}, 
        std::vector<std::string> deactivate_controllers = {})
    {
        if (activate_controllers.empty() && deactivate_controllers.empty())
        {
            return true;
        }
        if (!switch_controller_client_->wait_for_service(std::chrono::seconds(2)))
        {
            RCLCPP_WARN(this->get_logger(), "switch_controller service unavailable");
            return false;
        }
        auto request = std::make_shared<SwitchController::Request>();
        request->activate_controllers = activate_controllers;
        request->deactivate_controllers = deactivate_controllers;
        request->strictness = request->STRICT;
        request->activate_asap = true;

        std::stringstream activate_controllers_ss;
        for (const std::string& controller_name : activate_controllers)
        {
            activate_controllers_ss << controller_name << ", ";
        }
        RCLCPP_INFO(this->get_logger(), "Activating controllers: {%s}", activate_controllers_ss.str().c_str());
        std::stringstream deactivate_controllers_ss;
        for (const std::string& controller_name : deactivate_controllers)
        {
            deactivate_controllers_ss << " " << controller_name << ",";
        }
        RCLCPP_INFO(this->get_logger(), "Deactivating controllers: {%s}", deactivate_controllers_ss.str().c_str());

        auto result_future = switch_controller_client_->async_send_request(request);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
        {
            if (result_future.wait_for(std::chrono::milliseconds(50)) == std::future_status::ready) 
            {
                auto result = result_future.get();
                if (result->ok)
                {
                    RCLCPP_INFO(this->get_logger(), "Switching controllers succeeded");
                }
                else
                {
                    RCLCPP_WARN(this->get_logger(), "Switching controllers failed");
                }
                return result->ok;
            }
        }
        RCLCPP_WARN(this->get_logger(), "Timed out or shut down waiting for switch_controller");
        return false;
    }

    // Get a ControllerState message by name from a list of ControllerState messages
    ControllerState get_controller(
        std::vector<ControllerState> controllers_list,
        std::string controller_name)
    {
        for (ControllerState controller : controllers_list)
        {
            if (controller.name == controller_name)
            {
                return controller;
            }
        }
        return ControllerState();
    }

    // Get the names of the controllers in a controller list
    std::vector<std::string> get_controller_names(std::vector<ControllerState> controllers_list)
    {
        std::vector<std::string> names = {};
        for (ControllerState controller : controllers_list)
        {
            names.push_back(controller.name);
        }
        return names;
    }

    // Get active controllers (excluding controller_name) which claim required interfaces
    std::vector<ControllerState> get_conflicting_controllers(
        std::vector<ControllerState> controllers_list,
        std::string controller_name)
    {
        ControllerState target_controller = get_controller(controllers_list, controller_name);
        std::vector<std::string> required_command_interfaces = target_controller.required_command_interfaces;
        std::vector<ControllerState> conflicting_controllers = {};
        for (const ControllerState& controller : controllers_list)
        {
            if (controller.name == controller_name || controller.state != "active")
            {
                continue;
            }
            const std::vector<std::string>& claimed_interfaces = controller.claimed_interfaces;
            for (const std::string& command_interface : required_command_interfaces)
            {
                if (std::find(
                    claimed_interfaces.begin(), 
                    claimed_interfaces.end(), 
                    command_interface) 
                    != claimed_interfaces.end())
                {
                    conflicting_controllers.push_back(controller);
                    break;
                }
            }
        }
        return conflicting_controllers;
    }

    // Swap to trajectory controller, deactivating conflicting active controllers as needed
    bool to_trajectory_controller()
    {
        auto controllers_list = get_controllers_list();
        if (controllers_list.empty())
        {
            return false;
        }
        auto target_ctrl = get_controller(controllers_list, trajectory_controller_);
        auto conflicting_controllers_list = get_conflicting_controllers(controllers_list, trajectory_controller_);
        conflicting_controllers_ = get_controller_names(conflicting_controllers_list);
        std::vector<std::string> activate_controllers;
        activated_trajectory_controller_ = false;
        if (target_ctrl.state != "active")
        {
            activate_controllers.push_back(trajectory_controller_);
            activated_trajectory_controller_ = true;
        }
        if (activate_controllers.empty() && conflicting_controllers_.empty())
        {
            return true;
        }
        if (!switch_controller(activate_controllers, conflicting_controllers_))
        {
            activated_trajectory_controller_ = false;
            return false;
        }
        return true;
    }

    // Swap from trajectory controller, reactivating previously active controllers
    bool from_trajectory_controller()
    {
        if (!activated_trajectory_controller_ && conflicting_controllers_.empty())
        {
            return true;
        }
        std::vector<std::string> deactivate_controllers;
        if (activated_trajectory_controller_)
        {
            deactivate_controllers.push_back(trajectory_controller_);
        }
        const bool ok = switch_controller(conflicting_controllers_, deactivate_controllers);
        if (ok)
        {
            activated_trajectory_controller_ = false;
            conflicting_controllers_.clear();
        }
        return ok;
    }

    // Declare functions needed for the action server
    // Process action goals
    rclcpp_action::GoalResponse handle_goal(
        const rclcpp_action::GoalUUID & uuid,
        std::shared_ptr<const Action::Goal> goal)
    {
        RCLCPP_INFO(this->get_logger(), "Received goal request with target_name %s", goal->target_name.c_str());
        (void)uuid;
        if (goal_active_.exchange(true))
        {
            RCLCPP_WARN(this->get_logger(), "Rejecting goal '%s': another goal is already active", goal->target_name.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    };

    // Process action cancels
    rclcpp_action::CancelResponse handle_cancel(
        const std::shared_ptr<GoalHandle> goal_handle)
    {
        RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
        (void)goal_handle;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> mgi;
        {
            std::lock_guard<std::mutex> lock(mgi_init_mutex_);
            mgi = move_group_interface_;
        }
        if (mgi)
        {
            mgi->stop();
        }
        return rclcpp_action::CancelResponse::ACCEPT;
    };

    // Process action acceptances
    void handle_accepted(
        const std::shared_ptr<GoalHandle> goal_handle)
    {
        using namespace std::placeholders;
        if (execute_thread_.joinable())
        {
            execute_thread_.join();
        }
        execute_thread_ = std::thread(
            std::bind(&MoveToNamedTargetActionServer::execute, this, _1),
            goal_handle);
    };

    // Execute action
    void execute(const std::shared_ptr<GoalHandle> goal_handle) {
        std::lock_guard<std::mutex> lock(execute_mutex_);
        struct ActiveGuard {
            std::atomic<bool>& flag;
            ~ActiveGuard() { flag.store(false); }
        } active_guard{goal_active_};

        RCLCPP_INFO(this->get_logger(), "Move to named target initiated");
        const auto goal = goal_handle->get_goal();
        auto feedback = std::make_shared<Action::Feedback>();
        auto & error_code = feedback->error_code;
        auto result = std::make_shared<Action::Result>();
        error_code.val = moveit_msgs::msg::MoveItErrorCodes::FAILURE;

        if (!ensure_move_group_interface())
        {
            RCLCPP_ERROR(this->get_logger(), "MoveGroupInterface unavailable for named target execution");
            if (rclcpp::ok())
            {
                result->error_code = error_code;
                goal_handle->abort(result);
            }
            return;
        }

        if (!to_trajectory_controller())
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to switch to trajectory controller '%s'", trajectory_controller_.c_str());
            if (rclcpp::ok())
            {
                result->error_code = error_code;
                goal_handle->abort(result);
            }
            return;
        }

        bool canceled = false;
        if (goal_handle->is_canceling())
        {
            canceled = true;
        }
        else
        {
            std::vector<std::string> trajectory_controllers = {trajectory_controller_};
            move_group_interface_->setStartStateToCurrentState();
            try
            {
                move_group_interface_->setNamedTarget(goal->target_name);
                error_code = move_group_interface_->plan(plan_);
            }
            catch (const std::exception & e)
            {
                RCLCPP_ERROR(
                    this->get_logger(),
                    "Failed to set named target '%s': %s",
                    goal->target_name.c_str(),
                    e.what());
                error_code.val = moveit_msgs::msg::MoveItErrorCodes::INVALID_GOAL_CONSTRAINTS;
            }
            if (goal_handle->is_canceling())
            {
                canceled = true;
            }
            else if (error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
            {
                error_code = move_group_interface_->execute(plan_, trajectory_controllers);
                if (goal_handle->is_canceling())
                {
                    canceled = true;
                }
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Planning to '%s' failed (error_code=%d); skipping execution",
                            goal->target_name.c_str(), error_code.val);
            }
        }

        // Swap back from trajectory controller
        if (!from_trajectory_controller())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Failed to restore previous controller state after trajectory execution");
        }

        // Publish feedback
        goal_handle->publish_feedback(feedback);

        // Publish result
        if (rclcpp::ok()) {
            result->error_code = error_code;
            if (canceled)
            {
                goal_handle->canceled(result);
                RCLCPP_INFO(this->get_logger(), "Move to named target canceled");
            }
            else if (error_code.val == moveit_msgs::msg::MoveItErrorCodes::SUCCESS)
            {
                goal_handle->succeed(result);
                RCLCPP_INFO(this->get_logger(), "Move to named target succeeded");
            }
            else
            {
                goal_handle->abort(result);
                RCLCPP_INFO(this->get_logger(), "Move to named target failed");
            }
        }
    };
};  // class MoveToNamedTargetActionServer

}  // namespace morpheus_trajectory

RCLCPP_COMPONENTS_REGISTER_NODE(morpheus_trajectory::MoveToNamedTargetActionServer);

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    auto action_server = std::make_shared<morpheus_trajectory::MoveToNamedTargetActionServer>()->initialize();
    rclcpp::spin(action_server);
    rclcpp::shutdown();
    action_server = nullptr;
    return 0;
}