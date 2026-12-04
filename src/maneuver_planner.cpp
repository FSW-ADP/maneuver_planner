#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "maneuver_logic.hpp"
#include <car_msgs/msg/vehicle_state_stamped.hpp>
#include <new_route_msgs/msg/route_stamped.hpp>
#include <routegoal_msgs/msg/routegoal_stamped.hpp>
#include <v2x_service_msgs/msg/v2xservice_stamped.hpp>

#define ubyte unsigned char
#define uword unsigned short int

using namespace std::chrono_literals;
using std::placeholders::_1;


class ManeuverPlanner : public rclcpp::Node {
public:
    ManeuverPlanner()
            : Node("maneuver_planner") {
        pub_subgoal = this->create_publisher<routegoal_msgs::msg::RoutegoalStamped>("routegoal", 1);

        sub_route = this->create_subscription<new_route_msgs::msg::RouteStamped>(
                "local/route", 1, std::bind(&ManeuverPlanner::route_Callback, this, _1));
        sub_vehicle_state = this->create_subscription<car_msgs::msg::VehicleStateStamped>(
                "vehicle_state", 1, std::bind(&ManeuverPlanner::vehicle_stateCallback, this, _1));
        sub_travel_speed = this->create_subscription<std_msgs::msg::Float64>(
                "travel_speed", 1, std::bind(&ManeuverPlanner::travel_speed_callback, this, _1));
        sub_v2x_service = this->create_subscription<v2x_service_msgs::msg::V2xserviceStamped>(
                "v2x_service", 1, std::bind(&ManeuverPlanner::v2x_service_callback, this, _1));
        timer_ = this->create_wall_timer(100ms, std::bind(&ManeuverPlanner::fsm_step_callback, this));
    }

private:
    double minLaneLength_m = 300.0; // todo make param
    new_route_msgs::msg::Route route;
    v2x_service_msgs::msg::V2xservice v2x_service;
    double vel_ego = 0.0;
    double travel_speed = 0.0;
    int ad_level = 3;
    int tick_counter = 0;
    //double v2x_speed_limit = 500.0;
    //int v2x_designated_lane = 100;
    //double v2x_event_distance = 0.0;
    int v2x_cause_code = 0;
    double driven_distance;
    enum laneTypes_enum { NORMAL, EMERGENCY, MOTORWAY_ACCES, MOTORWAY_EXIT }; // for route_message 0 = normal, 1 = em, 2 = ma, 3 = me
    ManeuverLogic fsm;

        // Zaehlt die Segmente einer Spur, die zur Route gehoeren (Index < not_in_route_segment_index).
    // lastSeg = Index des letzten Routen-Segments der Spur.
    int countRouteSegments(int lane, int &lastSeg) const {
        lastSeg = -1;
        if (lane < 0 || lane >= (int)route.paths_start_segment_index.size()) return 0;
        const int limit = (int)route.not_in_route_segment_index;
        const int nSeg  = (int)route.segments.size();
        int ix = route.paths_start_segment_index.at(lane);
        int count = 0;
        while (ix >= 0 && ix < nSeg && ix < limit && count <= nSeg) { // count <= nSeg: Schutz vor Zyklen
            ++count;
            lastSeg = ix;
            const auto &fr = route.segments.at(ix).segment_front_ixs;
            ix = fr.empty() ? -1 : (int)fr.front();
        }
        return count;
    }

    // Setzt die Spur nach ihrem letzten Routen-Segment per Spurwechsel in der Route fort?
    // Nur die aeusseren Spuren zaehlen: Spur 1 schaut nach rechts, die hoechste Spur nach links.
    bool continuesViaLaneChange(int lane, int lastSeg, int nLanes) const {
        if (lastSeg < 0 || lastSeg >= (int)route.segments.size()) return false;
        const auto &s = route.segments.at(lastSeg);
        const int limit = (int)route.not_in_route_segment_index;
        const bool rightOk = (lane == 1)          && s.segment_right_ix >= 0 && s.segment_right_ix < limit;
        const bool leftOk  = (lane == nLanes - 1) && s.segment_left_ix  >= 0 && s.segment_left_ix  < limit;
        return rightOk || leftOk;
    }

    int selectBestLane() const {
        const int nLanes = (int)route.paths_start_segment_index.size();
        std::vector<int> count(nLanes, 0), last(nLanes, -1);
        int maxCount = 0;
        for (int i = 1; i < nLanes; ++i) {            // 0 = Dummy/Sonderspur
            count[i] = countRouteSegments(i, last[i]);
            maxCount = std::max(maxCount, count[i]);
        }
        if (maxCount == 0) return route.current_lane;  // nichts gefunden: bleib wo du bist

        // Regel 1: Spuren mit den meisten Routen-Segmenten
        std::vector<int> cand;                          // aufsteigend = von rechts nach links
        for (int i = 1; i < nLanes; ++i) if (count[i] == maxCount) cand.push_back(i);
        if (cand.size() == 1) return cand.front();

        // Regel 2: gleiche Segmentzahl -> Spur, deren Ende einen Spurwechsel in die Route erlaubt
        std::vector<int> withNb;
        for (int l : cand) if (continuesViaLaneChange(l, last[l], nLanes)) withNb.push_back(l);
        if (withNb.size() == 1) return withNb.front();
        if (withNb.size() > 1) {                        // mehrere: weniger Spurwechsel, sonst die rechte
            int best = withNb.front();
            for (int l : withNb)
                if (std::abs(l - (int)route.current_lane) < std::abs(best - (int)route.current_lane)) best = l;
            return best;
        }

        // Regel 3: keine Alternative -> Rechtsfahrgebot (kleinster Index = rechteste Spur)
        return cand.front();
    }

    void fsm_step_callback() {
        if (route.segments.empty()) { return; }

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
        if (route.segments.front().speed < v2x_service.speed_limit) { // todo now we also could ask for any speed in the future or even parallel lanes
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

        //RCLCPP_INFO(this->get_logger(), ("in lane: " + std::to_string(fsm.in.applicable_lane)).c_str());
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
        if(route.lanetype == EMERGENCY){
            for(int i = 1; i < v2x_service.applicable_lane.size() && i < route.paths.size(); i++){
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
        fsm.in.distance_counter = driven_distance;


        fsm.step();
        //RCLCPP_INFO(this->get_logger(), ("Out Speed: " + std::to_string(fsm.out.designated_speed)).c_str());
        //RCLCPP_INFO(this->get_logger(), ("Out Lane: " + std::to_string(fsm.out.designated_lane)).c_str());
        //RCLCPP_INFO(this->get_logger(), ("current lane: " + std::to_string(route.current_lane)).c_str());


        routegoal_msgs::msg::RoutegoalStamped routegoal_msgs;
        routegoal_msgs.header.stamp = this->now();
        //bool exists = std::find(std::begin(route.constrains.take_lane), std::end(route.constrains.take_lane), route.current_lane) != std::end(route.constrains.take_lane);
        bool exists = route.ending_m.at(route.current_lane) == -1 || route.ending_m.at(route.current_lane) >= minLaneLength_m; // todo wie viel meter sollte eine lane haben, damit sie noch activ befahren werden soll
        // todo zusätzlich sollte auch geprüft werden, ob eine spur durch einen spurwechsel weitergeht, diese spur ist dann zu bevorzugen, selbst wenn sie kürzer sein sollte (z.B. wenn de rinnere kurvenradius kürzer ist, als der äußere)
        if(!exists){
            if(gotRoute){
                routegoal_msgs.routegoal.lane = selectBestLane();
            }
        }else{
            routegoal_msgs.routegoal.lane = fsm.out.designated_lane;
        }
        //RCLCPP_INFO(this->get_logger(), ("lane exitsts: " + std::to_string(exists)).c_str());

        routegoal_msgs.routegoal.speed_kmh = fsm.out.designated_speed;
        routegoal_msgs.routegoal.trigger_distance = fsm.out.action_distance;
        routegoal_msgs.routegoal.alert_driver = fsm.out.alert_driver;
        routegoal_msgs.routegoal.road_sign_code = fsm.out.road_sign;
        routegoal_msgs.routegoal.duration_distance = fsm.out.event_distance;

        pub_subgoal->publish(routegoal_msgs);
        //RCLCPP_INFO(this->get_logger(), (std::string("Alert: ") + std::to_string((int) routegoal_msgs.routegoal.alert_driver)).c_str() );
        //RCLCPP_INFO(this->get_logger(), (std::string("sign code: ") + std::to_string((int) routegoal_msgs.routegoal.road_sign_code)).c_str());
        //RCLCPP_INFO(this->get_logger(), (std::string("action distance: ") + std::to_string(fsm.out.action_distance).c_str()).c_str());
        //RCLCPP_INFO(this->get_logger(), (std::string("event distance: ") + std::to_string(fsm.out.event_distance).c_str()).c_str());
    }

    void v2x_service_callback(v2x_service_msgs::msg::V2xserviceStamped::SharedPtr msg) {
        v2x_service = msg->service;
        tick_counter = 20;
        //v2x_designated_lane = msg->service.designated_lane;
        //v2x_speed_limit = msg->service.speed_limit;
        //v2x_event_distance = msg->service.event_distance;
        //v2x_cause_code = msg->service.cause_code;
    }

    void travel_speed_callback(const std_msgs::msg::Float64::SharedPtr msg) {
        travel_speed = msg->data;
    }

    void vehicle_stateCallback(const car_msgs::msg::VehicleStateStamped::SharedPtr msg) {
        vel_ego = (msg->vehicle_state.wheels.lf_speed.data +
                   msg->vehicle_state.wheels.rf_speed.data +
                   msg->vehicle_state.wheels.lr_speed.data +
                   msg->vehicle_state.wheels.rr_speed.data) / 4.0;
        driven_distance = msg->vehicle_state.distance_driven_m.data;
        ad_level = 3;
        if (!(bool) msg->vehicle_state.drivekit.steering_enabled.data) {
            ad_level = 0;
        }
    }

    void route_Callback(const new_route_msgs::msg::RouteStamped::SharedPtr msg) {
        route = msg->routes;
	gotRoute = true;
        //RCLCPP_INFO(this->get_logger(), (std::string("constrain speed: ") + std::to_string(route.segments.front().speed).c_str()).c_str());
    }

	bool gotRoute = false;

    rclcpp::Publisher<routegoal_msgs::msg::RoutegoalStamped>::SharedPtr pub_subgoal;

    rclcpp::Subscription<new_route_msgs::msg::RouteStamped>::SharedPtr sub_route;
    rclcpp::Subscription<car_msgs::msg::VehicleStateStamped>::SharedPtr sub_vehicle_state;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_travel_speed;
    rclcpp::Subscription<v2x_service_msgs::msg::V2xserviceStamped>::SharedPtr sub_v2x_service;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char *argv[]) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ManeuverPlanner>());
    rclcpp::shutdown();
    return 0;
}

