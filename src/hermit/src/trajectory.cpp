#include "rclcpp/rclcpp.hpp"

#include <rclcpp/parameter_client.hpp>
#include <urdf/model.h>
#include "geometry_msgs/msg/twist.hpp"

// #include "hermit/msg/leg_tip_pos_array.hpp"
#include "hermit_msg/msg/leg_tip_pos_array.hpp"
#include "hermit/util.hpp"



class trajectory : public rclcpp::Node
{
public: 
    trajectory() : 
        Node("trajectory") 
    {   
        /**
         * DECLARE PARAMS
         */
        this->declare_parameter("base_radius", 0.152);
        this->declare_parameter("coxa_len", 0.0923);
        this->declare_parameter("femur_len", 0.119);
        this->declare_parameter("shin_len", 0.245);
        this->declare_parameter("step_time", 1.0); 
        // this->declare_parameter("step_theta", 0.0); 
        this->declare_parameter("step_mag", 1.0); 


        /**
         * set initial values
         */
        nextS = hermitState::M1; 
        stepTheta = 0; 
        stepSpeed = 0; 
        stepRot = 0; 

        legBaseR = this->get_parameter("base_radius").as_double() + 
                    this->get_parameter("coxa_len").as_double() + 
                    this->get_parameter("femur_len").as_double(); 
        

        stepDist = 0.6 * legBaseR * 0.5; // attempt to a reasoanble distance. 
        stepHeight = stepDist;
        stepTime = 1.0; 
        
        trajResolution = 50; // 10 points per second

        centerPt = {
            {legBaseR * cos(M_PI/6     ), legBaseR * sin(M_PI/6    ), -this->get_parameter("shin_len").as_double()}, 
            {legBaseR * cos(M_PI/2     ), legBaseR * sin(M_PI/2    ), -this->get_parameter("shin_len").as_double()}, 
            {legBaseR * cos(M_PI*5/6   ), legBaseR * sin(M_PI*5/6  ), -this->get_parameter("shin_len").as_double()},
            {legBaseR * cos(-M_PI/6    ), legBaseR * sin(-M_PI/6   ), -this->get_parameter("shin_len").as_double()},
            {legBaseR * cos(-M_PI/2    ), legBaseR * sin(-M_PI/2   ), -this->get_parameter("shin_len").as_double()},
            {legBaseR * cos(-M_PI*5/6  ), legBaseR * sin(-M_PI*5/6 ), -this->get_parameter("shin_len").as_double()}
        }; 

        traj.push_back({centerPt[0]}); 
        traj.push_back({centerPt[1]}); 
        traj.push_back({centerPt[2]}); 
        traj.push_back({centerPt[3]}); 
        traj.push_back({centerPt[4]}); 
        traj.push_back({centerPt[5]}); 

        
        /**
         * TIP POSITION PUBLISHER
         */
        tipPosPub = this->create_publisher<hermit_msg::msg::LegTipPosArray>("/leg_tip_pos", 10);
        RCLCPP_INFO(this->get_logger(), "Publishing leg tip positions");
        

        timer_ = this->create_wall_timer(std::chrono::milliseconds((int)(1000/trajResolution)), 
            std::bind(&trajectory::send_waypoints, this));

        /**
         * CMD_VEL subscriber
         */
        cmdVelSub = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10, std::bind(&trajectory::cmd_vel_callback, this, std::placeholders::_1));
    }

    enum class hermitState{
        M1, 
        B1, 
        M2,
        B2, 
        COUNT, 
    }; 

private: 
    /** 
     * ATTRIBUTES
     */

    // subscriber and publisher
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmdVelSub;
    rclcpp::Publisher<hermit_msg::msg::LegTipPosArray>::SharedPtr tipPosPub;
    rclcpp::TimerBase::SharedPtr timer_;

    double legBaseR, stepDist, stepHeight; 
    double stepTheta, stepSpeed, stepRot; 
    double stepTime; 
    double rawSpeed; 
    double trajResolution; 
    hermitState nextS; 

    std::vector<pt> centerPt; 

    std::vector<std::vector<pt>> traj; // 6 legs, n traj, 3 xyz; 

    /**
     * Private Funcs
     */
    hermitState nextState(hermitState s){
        return (s == hermitState::B2) ? hermitState::M1 : static_cast<hermitState>(static_cast<int>(s) + 1);
    }
    
    void display_status(std::vector<pt> pts){
        for (size_t i = 0; i < pts.size(); ++i){
            RCLCPP_INFO(this->get_logger(), "%ld: (%f, %f, %f)", i, x(pts[i]), y(pts[i]), z(pts[i])); 
        }
    }

    bool get_target_pt(std::vector<pt> curPt, std::vector<pt> &targetPt){
        double mag = this->rawSpeed < 0.05? 0 : this->get_parameter("step_mag").as_double();
        // if (mag == 0 || this->speed < 0.05){
        if (mag == 0){
            // back_to_center(curPt); 
            RCLCPP_INFO(this->get_logger(), "using center point"); 
            return false; 
        }

        // double theta = this->get_parameter("step_theta").as_double(); 
        // theta = deg_to_rad(theta);
        double theta = this->stepTheta; 

        // std::vector<pt> targetPt = centerPt; 
        double dx, dy; 
        switch (nextS)
        {
        case hermitState::M1:
        case hermitState::M2: 
            dx = stepDist * cos(theta); 
            dy = stepDist * sin(theta); 
            RCLCPP_INFO(this->get_logger(), "dx: %f, dy: %f", dx, dy); 
            
            if (nextS == hermitState::M1){
                targetPt[0] = {x(targetPt[0]) + dx , y(targetPt[0]) + dy, z(targetPt[0])}; 
                targetPt[2] = {x(targetPt[2]) + dx , y(targetPt[2]) + dy, z(targetPt[2])}; 
                targetPt[4] = {x(targetPt[4]) + dx , y(targetPt[4]) + dy, z(targetPt[4])}; 
            }else{
                targetPt[1] = {x(targetPt[1]) + dx , y(targetPt[1]) + dy, z(targetPt[1])}; 
                targetPt[3] = {x(targetPt[3]) + dx , y(targetPt[3]) + dy, z(targetPt[3])}; 
                targetPt[5] = {x(targetPt[5]) + dx , y(targetPt[5]) + dy, z(targetPt[5])}; 
            }
            // display_status(curPt); 
            // display_status(targetPt); 
            break;

        case hermitState::B1: 
            dx = x(centerPt[0]) - x(curPt[0]); 
            dy = y(centerPt[0]) - y(curPt[0]); 
            RCLCPP_INFO(this->get_logger(), "dx: %f, dy: %f", dx, dy); 
            
            targetPt[0] = {x(curPt[0]) + dx , y(curPt[0]) + dy, z(curPt[0])}; 
            targetPt[1] = {x(curPt[1]) + dx , y(curPt[1]) + dy, z(curPt[1])}; 
            targetPt[2] = {x(curPt[2]) + dx , y(curPt[2]) + dy, z(curPt[2])}; 
            targetPt[3] = {x(curPt[3]) + dx , y(curPt[3]) + dy, z(curPt[3])}; 
            targetPt[4] = {x(curPt[4]) + dx , y(curPt[4]) + dy, z(curPt[4])}; 
            targetPt[5] = {x(curPt[5]) + dx , y(curPt[5]) + dy, z(curPt[5])}; 
            
            break; 

        case hermitState::B2: 
            dx = x(centerPt[1]) - x(curPt[1]); 
            dy = y(centerPt[1]) - y(curPt[1]); 
            RCLCPP_INFO(this->get_logger(), "dx: %f, dy: %f", dx, dy); 

            targetPt[0] = {x(curPt[0]) + dx , y(curPt[0]) + dy, z(curPt[0])}; 
            targetPt[1] = {x(curPt[1]) + dx , y(curPt[1]) + dy, z(curPt[1])}; 
            targetPt[2] = {x(curPt[2]) + dx , y(curPt[2]) + dy, z(curPt[2])}; 
            targetPt[3] = {x(curPt[3]) + dx , y(curPt[3]) + dy, z(curPt[3])}; 
            targetPt[4] = {x(curPt[4]) + dx , y(curPt[4]) + dy, z(curPt[4])}; 
            targetPt[5] = {x(curPt[5]) + dx , y(curPt[5]) + dy, z(curPt[5])}; 
            
            break; 

        default:
            RCLCPP_ERROR(this->get_logger(), "in default you shouldn't be here"); 
            break;
        }

        return true; 
    }

    void cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg){
        this->stepTheta = std::atan2(msg->linear.y, msg->linear.x); 
        this->rawSpeed = std::sqrt(msg->linear.x * msg->linear.x + msg->linear.y * msg->linear.y); 
        
        RCLCPP_INFO(this->get_logger(), "rawSpeed: %f", this->rawSpeed); 
    }

    void update_traj(std::vector<pt> curPt){
        // get x, y, r
        // normalize dir
        std::vector<pt> targetPt = centerPt; 
        bool shouldUpdate = get_target_pt(curPt, targetPt); 
        // display_status(curPt); 
        // display_status(targetPt); 

        RCLCPP_INFO(this->get_logger(), "nextState: %d", static_cast<int>(nextS)); 

        // check if 0. If 0 return center. 
        if (dist_to_target(curPt, targetPt) < 5e-6){
            // traj.push_back(targetPt); 
            traj.clear();
            traj.push_back({centerPt[0]}); 
            traj.push_back({centerPt[1]}); 
            traj.push_back({centerPt[2]}); 
            traj.push_back({centerPt[3]}); 
            traj.push_back({centerPt[4]}); 
            traj.push_back({centerPt[5]}); 
            RCLCPP_INFO(this->get_logger(), "close enough: %f", dist_to_target(curPt, targetPt)); 
            return; 
        }

        RCLCPP_INFO(this->get_logger(), "NOT CLOSE ENOUGH"); 

        // int totalPt = trajResolution * (this->get_parameter("step_mag").as_double() / this->speed); 
        double stepTime = this->get_parameter("step_time").as_double();
        int totalPt = trajResolution * stepTime; 
        // int totalPt = trajResolution * this->stepTime; 
        // totalPt = std::min(totalPt, 100); // avoid 0 division
        std::cout << "totalPt: " << totalPt << std::endl; 

        
        traj.clear(); 
        // move g1 don't change S
        switch (nextS) // this is reversed comparing to targetPt since they may 
        {
        case hermitState::M1:
        case hermitState::M2:
            traj.push_back(bezierCurve3D(curPt[0], moveUp(curPt[0], stepHeight), moveUp(centerPt[0], stepHeight), targetPt[0], totalPt)); 
            traj.push_back(bezierCurve3D(curPt[1], moveUp(curPt[1], stepHeight), moveUp(centerPt[1], stepHeight), targetPt[1], totalPt)); 
            traj.push_back(bezierCurve3D(curPt[2], moveUp(curPt[2], stepHeight), moveUp(centerPt[2], stepHeight), targetPt[2], totalPt)); 
            traj.push_back(bezierCurve3D(curPt[3], moveUp(curPt[3], stepHeight), moveUp(centerPt[3], stepHeight), targetPt[3], totalPt)); 
            traj.push_back(bezierCurve3D(curPt[4], moveUp(curPt[4], stepHeight), moveUp(centerPt[4], stepHeight), targetPt[4], totalPt)); 
            traj.push_back(bezierCurve3D(curPt[5], moveUp(curPt[5], stepHeight), moveUp(centerPt[5], stepHeight), targetPt[5], totalPt)); 
            

            if (shouldUpdate) nextS = nextState(nextS); 

            break;
        case hermitState::B1: 
        case hermitState::B2: 
            traj.push_back(linearTrajectory(curPt[0], targetPt[0], totalPt)); 
            traj.push_back(linearTrajectory(curPt[1], targetPt[1], totalPt)); 
            traj.push_back(linearTrajectory(curPt[2], targetPt[2], totalPt)); 
            traj.push_back(linearTrajectory(curPt[3], targetPt[3], totalPt)); 
            traj.push_back(linearTrajectory(curPt[4], targetPt[4], totalPt)); 
            traj.push_back(linearTrajectory(curPt[5], targetPt[5], totalPt)); 
            nextS = nextState(nextS); 
            
        default:
            break;
        }

    }

    void send_waypoints(){
        auto tipPosMsg = std::make_shared<hermit_msg::msg::LegTipPosArray>();

        static int trajIdx = 0; 
        std::vector<pt> nextWaypoint; 
        nextWaypoint.reserve(6); 

        std::vector<std::string> legName = {"lf", "lm" , "lb", "rf", "rm", "rb"};

        for (int i = 0; i < 6; ++i){
            auto tipPos = std::make_shared<hermit_msg::msg::LegTipPos>();
            // set the position of the legtippos message
            tipPos->point.header.stamp = this->now(); 
            tipPos->point.point.x = x(traj[i][trajIdx]); 
            tipPos->point.point.y = y(traj[i][trajIdx]); 
            tipPos->point.point.z = z(traj[i][trajIdx]); 
            
            nextWaypoint.push_back(traj[i][trajIdx]); 

            tipPos->name = legName[i];

            // add the legtippos message to the legtipposarray message
            tipPosMsg->tip_positions.push_back(*tipPos);
        }

        // publish the legtipposarray message
        tipPosPub->publish(*tipPosMsg);

        // update if last one
        trajIdx += 1; 
        if (trajIdx == (int)traj[0].size()){
            trajIdx = 0; 
            update_traj(nextWaypoint); 
        }

    }
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<trajectory>());
    rclcpp::shutdown();
    return 0;
}