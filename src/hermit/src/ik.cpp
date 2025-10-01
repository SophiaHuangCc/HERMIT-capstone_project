#include <string>
#include <unordered_map>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include <geometry_msgs/msg/point.hpp>
#include <urdf/model.h>

// #include "hermit/msg/leg_tip_pos.hpp"
// #include "hermit/msg/leg_tip_pos_array.hpp"
#include "hermit_msg/msg/leg_tip_pos_array.hpp"
#include "hermit/util.hpp"

class ik : public rclcpp::Node
{
    public: 
        ik() : 
            Node("ik") 
        {
            RCLCPP_INFO(this->get_logger(), "Starting ik node");
            this->declare_parameter("base_radius", 0.152);
            this->declare_parameter("coxa_len", 0.0923);
            this->declare_parameter("femur_len", 0.119);
            this->declare_parameter("shin_len", 0.245);
            
            // get urdf model and save basic params 
            get_urdf();

            // save dimensions by reading param from robot_state_publisher node. 

            // setup joint state publisher
            tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

            jointStatePub = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);
            init_joint_state_msg();
            
            // publish 100hz
            timer_ = this->create_wall_timer(std::chrono::milliseconds(100), 
                std::bind(&ik::publish_joint_state, this));

            init_base_transforms(); 

            // True ik
            // create leg tip sub and ik
            tipPosSub = this->create_subscription<hermit_msg::msg::LegTipPosArray>(
                "/leg_tip_pos", 10, 
                std::bind(&ik::ik_callback, this, std::placeholders::_1)); 


        }

    private: 
    // urdf model
    urdf::Model urdfModel;
    float baseRadius, coxaLen, femurLen, shinLen; 

    // tf2 buffer and listener
    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    
    // record all transformation from base_link to leg_abd;
    std::unordered_map<std::string, geometry_msgs::msg::TransformStamped> baseToLegAbd;
    std::unordered_map<std::string, float> jointStates;
    sensor_msgs::msg::JointState jointStateMsg;

    // subscriber and publisher 
    rclcpp::Subscription<hermit_msg::msg::LegTipPosArray>::SharedPtr tipPosSub; 
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr jointStatePub; 
    rclcpp::TimerBase::SharedPtr timer_;

    void init_base_transforms(){
        // Wait for the transforms to become available
        baseToLegAbd["lf"] = get_transform("lf_coxa", "base_link");
        // print_transformation(baseToLegAbd["lf"]); 
        baseToLegAbd["lm"] = get_transform("lm_coxa", "base_link");
        // print_transformation(baseToLegAbd["lm"]); 
        baseToLegAbd["lb"] = get_transform("lb_coxa", "base_link");
        // print_transformation(baseToLegAbd["lb"]); 
        baseToLegAbd["rf"] = get_transform("rf_coxa", "base_link");
        // print_transformation(baseToLegAbd["rf"]); 
        baseToLegAbd["rm"] = get_transform("rm_coxa", "base_link");
        // print_transformation(baseToLegAbd["rm"]); 
        baseToLegAbd["rb"] = get_transform("rb_coxa", "base_link");
        // print_transformation(baseToLegAbd["rb"]); 

        RCLCPP_INFO(this->get_logger(), "Got all base to leg abd transforms");
    }

    void init_joint_state_msg(){
        jointStateMsg.header.stamp = this->now();

        for (const auto& pair : jointStates) {
            jointStateMsg.name.push_back(pair.first);
            jointStateMsg.position.push_back(pair.second);
        }
        jointStatePub->publish(jointStateMsg);
    }

    void get_urdf(){
        /**
         * 1. get urdf from /robot_description in robot_state_publisher 
         * 2. save all rotational joints from urdfModel.joints_ 
         */
        auto param_client = std::make_shared<rclcpp::SyncParametersClient>(this, "robot_state_publisher");
        // Wait for the service to be available
        while (!param_client->wait_for_service(std::chrono::seconds(2))) {
            RCLCPP_WARN(this->get_logger(), "Waiting for parameter service of target_node...");
        }
        std::string urdf_str; 

        // Get the parameter (default to 0 if it doesn't exist)
        urdf_str = param_client->get_parameter<std::string>("robot_description", "");
        
        if (urdf_str.size() > 0){
            RCLCPP_INFO(this->get_logger(), "GOT URDF"); 
            // RCLCPP_INFO(this->get_logger(), "urdf: \n%s\n", this->urdf.c_str()); 
        }

        if (!this->urdfModel.initString(urdf_str)) {
            RCLCPP_ERROR(this->get_logger(), "Failed to parse URDF");
        }
        // display all joint names
        for (auto &joint : urdfModel.joints_){
            // RCLCPP_INFO(this->get_logger(), "Joint name: %s", joint.first.c_str());
            // // also display joint type
            // RCLCPP_INFO(this->get_logger(), "Joint type: %d", joint.second->type);
            if (joint.second->type == urdf::Joint::REVOLUTE){
                jointStates[joint.first] = 0.0;
            }
        }

    }

    geometry_msgs::msg::TransformStamped get_transform(std::string to, std::string from){
        /**
         * input names of 2 frames
         * return transformation 
         */
        geometry_msgs::msg::TransformStamped t;
        try {
            t = tf_buffer_->lookupTransform(
                to, from,
                tf2::TimePointZero,  
                tf2::durationFromSec(5.0) 
            );
        } catch (const tf2::TransformException & ex) {
            RCLCPP_INFO(
              this->get_logger(), "Could not transform %s to %s: %s",
              from.c_str(), to.c_str(), ex.what());
        }
        return t; 
    }

    void print_transformation(const geometry_msgs::msg::TransformStamped& transform_stamped) {
        // Print the header information
        std::cout << "Header:" << std::endl;
        std::cout << "  Stamp: " << transform_stamped.header.stamp.sec << "." << transform_stamped.header.stamp.nanosec << std::endl;
        std::cout << "  Frame ID: " << transform_stamped.header.frame_id << std::endl;
      
        // Print the child frame ID
        std::cout << "Child Frame ID: " << transform_stamped.child_frame_id << std::endl;
      
        // Print the translation component
        std::cout << "Translation:" << std::endl;
        std::cout << "  x: " << transform_stamped.transform.translation.x << std::endl;
        std::cout << "  y: " << transform_stamped.transform.translation.y << std::endl;
        std::cout << "  z: " << transform_stamped.transform.translation.z << std::endl;
      
        // Print the rotation component (quaternion)
        std::cout << "Rotation (Quaternion):" << std::endl;
        std::cout << "  x: " << transform_stamped.transform.rotation.x << std::endl;
        std::cout << "  y: " << transform_stamped.transform.rotation.y << std::endl;
        std::cout << "  z: " << transform_stamped.transform.rotation.z << std::endl;
        std::cout << "  w: " << transform_stamped.transform.rotation.w << std::endl;
    }

    std::pair<double, double> acos_wrap(double value){
        double angle = acos(value); 
        return std::make_pair(std::min(-angle, angle), std::max(-angle, angle)); 
    }

    void ik_core(geometry_msgs::msg::PointStamped point, float &abd, float &hip, float &knee){
        // do ik here 
        // return abd, hip, knee
        float coxaLen = this->get_parameter("coxa_len").as_double();
        float femurLen = this->get_parameter("femur_len").as_double();
        float shinLen = this->get_parameter("shin_len").as_double();

        // RCLCPP_INFO(this->get_logger(), "leg_frame_point: %f, %f, %f", point.point.x, point.point.y, point.point.z);
        abd = atan2(point.point.y, point.point.x);
        
        hip = 0; 
        knee = 0; 

        // calculate hip and knee
        float x = sqrt(point.point.x * point.point.x + point.point.y * point.point.y) - coxaLen;

        /**
         * need to put a negative due to the fact legs hip and knee are rotating on z-x plane
         * 0 position is pointing toward x axis --> positive is down, negative is up. 
         * for both hip and knee, the positive direction is down, negative is up.
         * which leads to the -z/+x quadrant being the positive atan2(y, x) range. 
         */
        float y = -point.point.z; 

        // 1. consider if target point is in workspace. 
        // verify if the point is in workspace
        float dist = sqrt(x * x + y * y);
        if (dist > (femurLen + shinLen)){
            RCLCPP_ERROR(this->get_logger(), "Point is out of workspace: too far");
            // print x, y 
            RCLCPP_INFO(this->get_logger(), "x: %f, y: %f", x, y);
            knee = 0; 
            hip = atan2(y, x);
            return; 
        } else if (dist < abs(shinLen - femurLen)){
            RCLCPP_ERROR(this->get_logger(), "Point is out of workspace: too close");
            // print x, y   
            RCLCPP_INFO(this->get_logger(), "x: %f, y: %f", x, y);
            knee = 0;
            hip = atan2(y, x);
            return;
        }

        // normal case 
        double v = (x*x + y*y - femurLen*femurLen - shinLen*shinLen) / (2 * femurLen * shinLen);
        std::pair<double, double> knee_angles = acos_wrap(v);
        
        // always choose the elbow up (aka. tip down) solution --> knee positive to point down. 
        knee = knee_angles.second; 
        hip = atan2(y, x) - atan2(shinLen * sin(knee), femurLen + shinLen * cos(knee));

        // 2. consider if resolved joint angle reaches joint limit 
        
        
    }

    void ik_callback(const hermit_msg::msg::LegTipPosArray::SharedPtr msg){
        // loop through all legs and do ik 
        static int counter = 0;
        counter++;
        // RCLCPP_INFO(this->get_logger(), "ik_callback: %d", counter);
        for (const auto &tipPos : msg->tip_positions){
            if(baseToLegAbd.find(tipPos.name) == baseToLegAbd.end()){
                RCLCPP_ERROR(this->get_logger(), "No transform from base_link to %s", tipPos.name.c_str()); 
                continue; 
            }
            // do ik 
            geometry_msgs::msg::PointStamped legFramePoint;
            geometry_msgs::msg::PointStamped inputPoint = tipPos.point;
            // print the inputPoint
            tf2::doTransform(tipPos.point, legFramePoint, baseToLegAbd[tipPos.name]); 
            float abd, hip, knee = 0; 
            ik_core(legFramePoint, abd, hip, knee);
            // print the result
            // RCLCPP_INFO(this->get_logger(), "abd: %f, hip: %f, knee: %f", abd, hip, knee);
            // check if nan 
            if (isnan(abd) || isnan(hip) || isnan(knee)){
                RCLCPP_ERROR(this->get_logger(), "NAN value in ik result");
            }else{ 
                jointStates[tipPos.name + "_abd"] = abd;
                jointStates[tipPos.name + "_hip"] = hip;
                jointStates[tipPos.name + "_knee"] = knee;
            }
        }

        {
            // update saved value
            // use mutex protect this part

        }
        return; 
    }

    void publish_joint_state(){
        // RCLCPP_INFO(this->get_logger(), "jointStateMsg length: %d", jointStateMsg.position.size());
        jointStateMsg.header.stamp = this->now();
        jointStateMsg.name.clear(); 
        jointStateMsg.position.clear(); 
        for (const auto& pair : jointStates) {
            jointStateMsg.name.push_back(pair.first);
            jointStateMsg.position.push_back(pair.second);
            // print the joint name and position
        }
        jointStatePub->publish(jointStateMsg); 

        /**
         * saving csv infos
         */

        // std::vector<int> csvVec = {
        //     radToCMD(jointStates["lf_abd"]), radToCMD(jointStates["lf_hip"]), radToCMD(jointStates["lf_knee"]), 
        //     radToCMD(jointStates["lb_abd"]), radToCMD(jointStates["lb_hip"]), radToCMD(jointStates["lb_knee"]), 
        //     radToCMD(jointStates["rm_abd"]), radToCMD(jointStates["rm_hip"]), radToCMD(jointStates["rm_knee"])
        // }; 

        // appendToCSV("output.csv", csvVec); 
    }
}; 

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ik>());
    rclcpp::shutdown();
    return 0; 
}