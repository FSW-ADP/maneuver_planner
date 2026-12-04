#ifndef MANEUVER_PLANNER_MANEUVER_PLANNER_COMPONENT_HPP_
#define MANEUVER_PLANNER_MANEUVER_PLANNER_COMPONENT_HPP_

#include <chrono>
#include <iostream>
#include <memory>
#include <string>

// -- mandatory:
#include "rclcpp/rclcpp.hpp"
#include "rclcpp/subscription_options.hpp" // only needed for statistics topic: https://docs.ros.org/en/galactic/Tutorials/Topics/Topic-Statistics-Tutorial.html
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
// --

// ROS messages:
#include "maneuver_logic.hpp"
#include "std_msgs/msg/float64.hpp"
#include <car_msgs/msg/vehicle_state_stamped.hpp>
#include <new_route_msgs/msg/route_stamped.hpp>
#include <routegoal_msgs/msg/routegoal_stamped.hpp>
#include <v2x_service_msgs/msg/v2xservice_stamped.hpp>

// ROS services:
// #include "lifecycle_msgs/srv/change_state.hpp"
// #include "lifecycle_msgs/srv/get_state.hpp"

constexpr char DEFAULT_NODE_NAME[] = "maneuver_planner"; // will be overwritten when using launch file

namespace FHAC
{

class maneuver_planner : public rclcpp_lifecycle::LifecycleNode
{
  public:
    maneuver_planner(const rclcpp::NodeOptions &options);

    /// Transition callback for state error
    /**
     * on_error callback is being called when the lifecycle node
     * enters the "error" state.
     */
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_error(const rclcpp_lifecycle::State &previous_state);

    /// Transition callback for state shutting down
    /**
     * on_shutdown callback is being called when the lifecycle node
     * enters the "shutting down" state.
     */
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State &previous_state);

    /// Transition callback for state configuring
    /**
     * on_configure callback is being called when the lifecycle node
     * enters the "configuring" state.
     * Depending on the return value of this function, the state machine
     * either invokes a transition to the "inactive" state or stays
     * in "unconfigured".
     * TRANSITION_CALLBACK_SUCCESS transitions to "inactive"
     * TRANSITION_CALLBACK_FAILURE transitions to "unconfigured"
     * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
     */
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_configure(const rclcpp_lifecycle::State &);

    /// Transition callback for state activating
    /**
     * on_activate callback is being called when the lifecycle node
     * enters the "activating" state.
     * Depending on the return value of this function, the state machine
     * either invokes a transition to the "active" state or stays
     * in "inactive".
     * TRANSITION_CALLBACK_SUCCESS transitions to "active"
     * TRANSITION_CALLBACK_FAILURE transitions to "inactive"
     * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
     *
     */
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_activate(const rclcpp_lifecycle::State &);

    /// Transition callback for state deactivating
    /**
     * on_deactivate callback is being called when the lifecycle node
     * enters the "deactivating" state.
     * Depending on the return value of this function, the state machine
     * either invokes a transition to the "inactive" state or stays
     * in "active".
     * TRANSITION_CALLBACK_SUCCESS transitions to "inactive"
     * TRANSITION_CALLBACK_FAILURE transitions to "active"
     * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
     */
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &);

    /// Transition callback for state cleaningup
    /**
     * on_cleanup callback is being called when the lifecycle node
     * enters the "cleaningup" state.
     * Depending on the return value of this function, the state machine
     * either invokes a transition to the "unconfigured" state or stays
     * in "inactive".
     * TRANSITION_CALLBACK_SUCCESS transitions to "unconfigured"
     * TRANSITION_CALLBACK_FAILURE transitions to "inactive"
     * TRANSITION_CALLBACK_ERROR or any uncaught exceptions to "errorprocessing"
     */
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State &);

  private:
    enum laneTypes_enum
    {
        NORMAL,
        EMERGENCY,
        MOTORWAY_ACCES,
        MOTORWAY_EXIT
    };                              // for route_message 0 = normal, 1 = em, 2 = ma, 3 = me
    double minLaneLength_m = 300.0; // todo make param // todo wie viel meter sollte eine lane haben, damit sie noch activ befahren werden soll

    double driven_distance;
    std::chrono::time_point<std::chrono::high_resolution_clock> time_stamp_of_last_speed_callback;
    new_route_msgs::msg::Route route;
    v2x_service_msgs::msg::V2xservice v2x_service;
    double vel_ego = 0.0;
    double travel_speed = 0.0;
    int ad_level = 3;
    int tick_counter = 0;
    // double v2x_speed_limit = 500.0;
    // int v2x_designated_lane = 100;
    // double v2x_event_distance = 0.0;
    int v2x_cause_code = 0;

    ManeuverLogic fsm;
    bool pDebugMode = true;

    rclcpp_lifecycle::LifecyclePublisher<routegoal_msgs::msg::RoutegoalStamped>::SharedPtr pub_subgoal;

    rclcpp::Subscription<new_route_msgs::msg::RouteStamped>::SharedPtr sub_route;
    rclcpp::Subscription<car_msgs::msg::VehicleStateStamped>::SharedPtr sub_vehicle_state;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_travel_speed;
    rclcpp::Subscription<v2x_service_msgs::msg::V2xserviceStamped>::SharedPtr sub_v2x_service;
    rclcpp::TimerBase::SharedPtr timer_;

    void route_Callback(const new_route_msgs::msg::RouteStamped::SharedPtr msg);
    void vehicle_stateCallback(const car_msgs::msg::VehicleStateStamped::SharedPtr msg);
    void travel_speed_callback(const std_msgs::msg::Float64::SharedPtr msg);
    void v2x_service_callback(v2x_service_msgs::msg::V2xserviceStamped::SharedPtr msg);
    void fsm_step_callback();

    // Helper function for better Parameter handling
    template <typename T> void getParam(std::string paramName, T defValue, T &outVal, std::string log_info = std::string());
    // <---- Utility functions
};

} // namespace FHAC

#endif // MANEUVER_PLANNER_MANEUVER_PLANNER_COMPONENT_HPP_
