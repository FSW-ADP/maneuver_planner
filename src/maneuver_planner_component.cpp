#include "../include/maneuver_planner/maneuver_planner_component.hpp"

// #include "rclcpp/parameter.hpp"


using std::placeholders::_1;
using namespace std::chrono_literals;


namespace FHAC
{
    //---> Constructor
    maneuver_planner::maneuver_planner(const rclcpp::NodeOptions & options)
            : rclcpp_lifecycle::LifecycleNode(DEFAULT_NODE_NAME, options)
    {
        driven_distance = 0.0;
        time_stamp_of_last_speed_callback = std::chrono::high_resolution_clock::now();
        // This Constructor should be in all Nodes more or less the same:

        RCLCPP_INFO(get_logger(), "********************************");
        RCLCPP_INFO(get_logger(), "    maneuver_planner Component    ");
        RCLCPP_INFO(get_logger(), "********************************");
        RCLCPP_INFO(get_logger(), " * namespace: %s", get_namespace()); // the namespace and nodeName is set by the launch file
        RCLCPP_INFO(get_logger(), " * node name: %s", get_name());      //
        RCLCPP_INFO(get_logger(), "********************************");

        // Parameters initialization ---->
        RCLCPP_INFO(get_logger(), "*** maneuver_planner INIT parameters ***");

        getParam( "general.debug_mode", pDebugMode, pDebugMode );
        if (pDebugMode) {
            rcutils_ret_t res = rcutils_logging_set_logger_level(get_logger().get_name(), RCUTILS_LOG_SEVERITY_DEBUG);

            if (res != RCUTILS_RET_OK) {
                RCLCPP_INFO(get_logger(), "Error setting DEBUG level fot logger");
            } else {
                RCLCPP_INFO(get_logger(), "*** Debug Mode enabled ***");
            }
        } else {
            rcutils_ret_t res = rcutils_logging_set_logger_level(get_logger().get_name(), RCUTILS_LOG_SEVERITY_INFO);

            if (res != RCUTILS_RET_OK) {
                RCLCPP_INFO(get_logger(), "Error setting INFO level for logger");
            }
        }
        RCLCPP_INFO(get_logger(), "*** maneuver_planner finished INIT parameters ***");
        // <---- Parameters initialization
    }
// <--- Constructor

// ----> Lifecycle States
//////// ON_CONFIGURE ////////
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn maneuver_planner::on_configure(
            const rclcpp_lifecycle::State&)
    {

        pub_subgoal = this->create_publisher<routegoal_msgs::msg::RoutegoalStamped>("routegoal", 1);

        sub_route = this->create_subscription<new_route_msgs::msg::RouteStamped>(
                "local/route", 1, std::bind(&maneuver_planner::route_Callback, this, _1));
        sub_vehicle_state = this->create_subscription<car_msgs::msg::VehicleStateStamped>(
                "vehicle_state", 1, std::bind(&maneuver_planner::vehicle_stateCallback, this, _1));
        sub_travel_speed = this->create_subscription<std_msgs::msg::Float64>(
                "travel_speed", 1, std::bind(&maneuver_planner::travel_speed_callback, this, _1));
        sub_v2x_service = this->create_subscription<v2x_service_msgs::msg::V2xserviceStamped>(
                "v2x_service", 1, std::bind(&maneuver_planner::v2x_service_callback, this, _1));


        RCLCPP_INFO(get_logger(), "on_configure() is called.");
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

//////// ON_ACTIVATE ////////
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn maneuver_planner::on_activate(
            const rclcpp_lifecycle::State&)
    {
        // validating a Transition
        // if return FAILURE the transition gets canceled automatically:
        if(false) { // currPos.lat == 0 || currPos.lon == 0
            RCLCPP_WARN(get_logger(), "Transition not possible: no GPS signal recieved");
            return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::FAILURE;
        }


        // start timer for path calculation
        RCLCPP_INFO(get_logger(), " * starting timer...");
        timer_ = this->create_wall_timer(100ms, std::bind(&maneuver_planner::fsm_step_callback, this));


        // activate publisher so they actually publish
        pub_subgoal->on_activate();

        RCUTILS_LOG_INFO_NAMED(get_name(), "on_activate() is called.");
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

//////// ON_DEACTIVATE ////////
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn maneuver_planner::on_deactivate(
            const rclcpp_lifecycle::State&)
    {
        // deactivate publisher
        // walltimer goes on but nothing gets published
        pub_subgoal->on_deactivate();

        RCUTILS_LOG_INFO_NAMED(get_name(), "on_deactivate() is called.");
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

//////// ON_CLEANUP ////////
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn maneuver_planner::on_cleanup(
            const rclcpp_lifecycle::State&)
    {
        pub_subgoal.reset();
        sub_route.reset();
        sub_travel_speed.reset();
        sub_vehicle_state.reset();
        timer_->reset();
        timer_->cancel();
        fsm = ManeuverLogic();

        RCUTILS_LOG_INFO_NAMED(get_name(), "on cleanup is called.");
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

//////// ON_SHUTDOWN ////////
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn maneuver_planner::on_shutdown(
            const rclcpp_lifecycle::State& previous_state)
    {

        pub_subgoal.reset();
        sub_route.reset();
        sub_travel_speed.reset();
        sub_vehicle_state.reset();
        timer_->reset();
        fsm = ManeuverLogic();

        RCUTILS_LOG_INFO_NAMED(get_name(), "on shutdown is called.");
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }

//////// ON_ERROR ////////
    rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn maneuver_planner::on_error(
            const rclcpp_lifecycle::State& previous_state)
    {
        // things that should be executed when the Node goes into Error state

        RCUTILS_LOG_INFO_NAMED(get_name(), "on error is called.");
        return rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS;
    }
// <---- Lifecycle States



/**
 * @brief Helper function for better Parameter handling
 *
 * @tparam T
 * @param paramName
 * @param defValue
 * @param outVal
 * @param log_info
 */
    template<typename T>
    void maneuver_planner::getParam(std::string paramName, T defValue, T& outVal, std::string log_info )
    {
        declare_parameter(paramName, rclcpp::ParameterValue(defValue) );

        if (!get_parameter(paramName, outVal)) {
            RCLCPP_WARN_STREAM(get_logger(), "The parameter '" << paramName << "' is not available or is not valid, using the default value: " <<  defValue);
        }

        if ( !log_info.empty() ) {
            RCLCPP_INFO_STREAM(get_logger(),  log_info << outVal );
        }
    }


    void maneuver_planner::fsm_step_callback() {
        //Set in_emergency_lane_availabile
        fsm.in.emergency_lane_available = false;
        if (route.lanetype == EMERGENCY) {
            fsm.in.emergency_lane_available = true;
        }

        //Set in_current_lane
        fsm.in.current_lane = route.current_lane;

        //Set in_ad_level
        fsm.in.ad_level = ad_level;

        //Set in_current_speed
        fsm.in.current_speed = vel_ego;

        //Set in_speed_limit
        if (route.segments.front().speed < v2x_service.speed_limit) {
            fsm.in.speed_limit = route.segments.front().speed;
        } else {
            fsm.in.speed_limit = v2x_service.speed_limit;
        }

        //Set in_designated_lane TODO Proof if in route constrain
        //fsm.in.designated_lane = v2x_service.designated_lane;

        //Set in_event_distance
        fsm.in.event_distance = v2x_service.event_distance;

        if (tick_counter <= 0) {
            tick_counter = 0;
            v2x_service.szenario_code = 0;
        } else {
            tick_counter--;
        }
        //Set in_cause_code TODO V2X input
        fsm.in.scenario_code = v2x_service.szenario_code;

        //set in_applicable_lane
        //if(route.lanetype == EMERGENCY){
        fsm.in.applicable_lane = v2x_service.applicable_lane[route.current_lane];
        //}else{
        //    fsm.in.applicable_lane = v2x_service.applicable_lane[route.current_lane+1];
        //}

	//RCLCPP_DEBUG(this->get_logger(), (" route current lane: " + std::to_string(route.current_lane)).c_str());
        //RCLCPP_DEBUG(this->get_logger(), ("applicable in current lane: " + std::to_string(fsm.in.applicable_lane)).c_str());
        //set in_all_lanes
        fsm.in.all_lanes = true;
        if(route.lanetype == EMERGENCY){
            for(int i = 0; i < v2x_service.applicable_lane.size() && i < route.paths.size(); i++){
                if(!v2x_service.applicable_lane[i]){
                    fsm.in.all_lanes = false;
                    break;
                }
            }
        }else{
            for(int i = 1; i < v2x_service.applicable_lane.size() && i < route.paths.size(); i++){
                if(!v2x_service.applicable_lane[i]){
                    fsm.in.all_lanes = false;
                    break;
                }
            }
        }
        //set in_open_lane
        //find closest non applicable lane
        int minDistance = 100;
        int current = -1;
        /*if(route.lanetype == EMERGENCY){
            for(int i = 0; i < v2x_service.applicable_lane.size() && i < route.paths.size(); i++){
                if(!v2x_service.applicable_lane[i]){ //sign not for lane
                    if(abs(route.current_lane-i) < minDistance ){
                        minDistance = abs(route.current_lane-i);
                        current = i;
                    }
                }
            }
        }else{
            for(int i = 1; i < v2x_service.applicable_lane.size() && i < route.paths.size(); i++){
                if(!v2x_service.applicable_lane[i]){ //sign not for lane
                    if(abs(route.current_lane-i) < minDistance ){
                        minDistance = abs(route.current_lane-i);
                        current = i;
                    }
                }
            }
        }*/

        std::vector<int> available_lanes, take_lanes;
        for (int i = 1; i < route.ending_m.size(); ++i) { // todo this ignores MA / EM, don't know if they should be included if we ourselves are on one?
            if (route.ending_m.at(i) >= minLaneLength_m){
                available_lanes.push_back(i);
            }
        }

        for (int i = 0; i < available_lanes.size(); ++i) {
            bool closed = false;
            for (int j = 0; j < v2x_service.applicable_lane.size(); ++j) {
                if(v2x_service.applicable_lane[j] && available_lanes[i] == j){
                    closed = true;
                    break;
                }
            }
            if(!closed){
                take_lanes.push_back(available_lanes[i]);
            }
        }

        for (int i = 0; i < take_lanes.size(); ++i) {
            //std::cout << "-----" << take_lanes[i] << std::endl;
            //RCLCPP_INFO(this->get_logger(), ("---" + std::to_string(take_lanes[i]).c_str());
            //RCLCPP_INFO(this->get_logger(), ("take lane: " + std::to_string(take_lanes[i])).c_str());
        }

        if(take_lanes.size() == 1) {
            current = take_lanes[0];
        }else{
            for (int i = 0; i < take_lanes.size(); ++i) {
                if (abs(route.current_lane - take_lanes[i]) < minDistance) {
                    minDistance = abs(route.current_lane - take_lanes[i]);
                    current = take_lanes[i];
                }
            }
        }


        fsm.in.open_lane = current;

        //Set in_travel_speed
        double temp_speed = 0;
        if (travel_speed > route.segments.front().speed) {
            temp_speed = route.segments.front().speed;
        } else {
            temp_speed = travel_speed;
        }
        fsm.in.travel_speed = temp_speed;

        //Set in action distance
        fsm.in.action_distance = v2x_service.action_distance;

        //Set in distance_counter
        fsm.in.distance_counter = driven_distance;


        fsm.step();
        //RCLCPP_DEBUG(this->get_logger(), ("Out Speed: " + std::to_string(fsm.out.designated_speed)).c_str());
        //RCLCPP_DEBUG(this->get_logger(), ("Out Lane: " + std::to_string(fsm.out.designated_lane)).c_str());
        //RCLCPP_DEBUG(this->get_logger(), ("current lane: " + std::to_string(route.current_lane)).c_str());
        //RCLCPP_INFO(this->get_logger(), ("stop dist: " + std::to_string(fsm.out.stop_distance)).c_str());


        routegoal_msgs::msg::RoutegoalStamped routegoal_msgs;
        routegoal_msgs.header.stamp = this->now();
        //bool exists = std::find(std::begin(route.constrains.take_lane), std::end(route.constrains.take_lane), route.current_lane) != std::end(route.constrains.take_lane);
        bool exists = route.ending_m.at(route.current_lane) == -1 || route.ending_m.at(route.current_lane) >= minLaneLength_m;
        //RCLCPP_DEBUG(this->get_logger(), ("lane exitsts: " + std::to_string(exists)).c_str());
        //if(exists){
        routegoal_msgs.routegoal.lane = fsm.out.designated_lane;
        /* }else{
             if(!route.lanetype == EMERGENCY){
                 routegoal_msgs.routegoal.lane = 1;
             }else{
                 routegoal_msgs.routegoal.lane = fsm.out.designated_lane;
             }
         }*/

        routegoal_msgs.routegoal.speed_kmh = fsm.out.designated_speed;
        routegoal_msgs.routegoal.trigger_distance = fsm.out.action_distance;
        routegoal_msgs.routegoal.alert_driver = fsm.out.alert_driver;
        routegoal_msgs.routegoal.road_sign_code = fsm.out.road_sign;
        routegoal_msgs.routegoal.duration_distance = fsm.out.event_distance;
        

        if(routegoal_msgs.routegoal.duration_distance == 0 && routegoal_msgs.routegoal.trigger_distance && (v2x_service.action_distance != 0 || v2x_service.event_distance != 0)){
            v2x_service = v2x_service_msgs::msg::V2xservice();
        }
        
        if(routegoal_msgs.routegoal.road_sign_code == 3){ //cause matlab is wierd
               routegoal_msgs.routegoal.duration_distance = 0;
        }

        pub_subgoal->publish(routegoal_msgs);
        //RCLCPP_DEBUG(this->get_logger(), (std::string("Alert: ") + std::to_string((int) routegoal_msgs.routegoal.alert_driver)).c_str() );
        //RCLCPP_DEBUG(this->get_logger(), (std::string("sign code: ") + std::to_string((int) routegoal_msgs.routegoal.road_sign_code)).c_str());
        //RCLCPP_DEBUG(this->get_logger(), (std::string("action distance: ") + std::to_string(fsm.out.action_distance).c_str()).c_str());
        //RCLCPP_DEBUG(this->get_logger(), (std::string("event distance: ") + std::to_string(fsm.out.event_distance).c_str()).c_str());
    }

    void maneuver_planner::v2x_service_callback(v2x_service_msgs::msg::V2xserviceStamped::SharedPtr msg) {
        v2x_service = msg->service;
        tick_counter = 20;
        //v2x_designated_lane = msg->service.designated_lane;
        //v2x_speed_limit = msg->service.speed_limit;
        //v2x_event_distance = msg->service.event_distance;
        //v2x_cause_code = msg->service.cause_code;
    }

    void maneuver_planner::travel_speed_callback(const std_msgs::msg::Float64::SharedPtr msg) {
        travel_speed = msg->data;
        auto time_stamp_of_this_speed_callback = std::chrono::high_resolution_clock::now();
        auto diff = std::chrono::duration_cast<std::chrono::seconds>(time_stamp_of_this_speed_callback-time_stamp_of_last_speed_callback).count();
        double diff_in_sec = double(diff)/1000000;
        driven_distance += travel_speed / 3.6 * diff_in_sec;
        time_stamp_of_last_speed_callback = time_stamp_of_this_speed_callback;
    }

    void maneuver_planner::vehicle_stateCallback(const car_msgs::msg::VehicleStateStamped::SharedPtr msg) {
        vel_ego = (msg->vehicle_state.wheels.lf_speed.data +
                   msg->vehicle_state.wheels.rf_speed.data +
                   msg->vehicle_state.wheels.lr_speed.data +
                   msg->vehicle_state.wheels.rr_speed.data) / 4.0;
        ad_level = 3;
        if (!(bool) msg->vehicle_state.drivekit.steering_enabled.data) {
            ad_level = 0;
        }
    }

    void maneuver_planner::route_Callback(const new_route_msgs::msg::RouteStamped::SharedPtr msg) {
        route = msg->routes;
        //RCLCPP_DEBUG(this->get_logger(), (std::string("constrain speed: ") + std::to_string(route.segments.front().speed).c_str()).c_str());
    }

}  // namespace FHAC


#include "rclcpp_components/register_node_macro.hpp"
// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable when its library
// is being loaded into a running process.
//CLASS_LOADER_REGISTER_CLASS(FHAC::maneuver_planner, rclcpp_lifecycle::LifecycleNode)

RCLCPP_COMPONENTS_REGISTER_NODE(FHAC::maneuver_planner)
