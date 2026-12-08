#ifndef POINT_TO_OBJECT
#define POINT_TO_OBJECT

#include <rclcpp/rclcpp.hpp>
#include <opencv2/opencv.hpp>
#include <vector>
#include <kdl/frames.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <kdl/tree.hpp>
#include <kdl/chain.hpp>
#include <kdl/jntarray.hpp>
#include <kdl/chainiksolverpos_lma.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <std_msgs/msg/string.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

/**
 * Solution to take-home assignment 16
 * Applied Robotics
 */
class PointToObject : public rclcpp::Node
{
public:
    /**
     * constructor
     */
    PointToObject();

    /**
     * Destructor
     */
    ~PointToObject() = default;

    /**
     * Initialize the movegroup and set movement speed scaling
     */
    void initMoveGroup();

    /**
     * Loads image from images/ folder, detects location 
     */
    void moveToLocation();

private:

    /**
     * Finds the centroid location of an image in pixels
     * @param image The image to process
     * @return Object centroid location in pixels
     */
    std::vector<cv::Point2d> findCentroid(const cv::Mat & image);
    
    /**
     * Transforms contour pixel location to location in robot base frame
     * @param centroid Object centroid location in pixels
     * @return Object centroid position in robot base frame
     */
    KDL::Vector pixelToBase(const std::vector<cv::Point2d> & centroid);

    /**
     * Solves the inverse kinematics. 
     * If the IK succeeds, move the robot using moveJoints(). 
     * If that succeeds, compute error metrics using computeErrorMetrics()
     * @param position The goal position
     */
    void solveIKAndMoveRobot(const KDL::Vector & position);

    /**
     * Moves joints to specified angles
     * @return True if successful, False otherwise
     */
    bool moveJoints();

    /**
     * Callback for the /robot_description topic
     */
    void robotDescriptionCallback(const std_msgs::msg::String& msg);

    // Camera intrinsic parameters (FAKE)
    cv::Mat K_;
    cv::Mat D_;

    // height of puck in robot base frame
    double Z_b_ = 0.0254; 

    // Lab 5 results (FAKE)
    KDL::Frame T_b_c_;

    // Upper and lower HSV limits 
    cv::Scalar lower_limit_ = {100, 150, 30};
    cv::Scalar upper_limit_ = {140, 255, 255};

    // subscriber for the robot description
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr robot_description_sub_;

    // Robot path planning
    moveit::planning_interface::MoveGroupInterface::Plan plan_;
    std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;

    std::vector<double> target_joint_angs_ = {0.0,0.0,0.0,0.0,0.0,0.0};
    Eigen::Quaterniond ee_orientation_;

    // KDL
    KDL::Tree tree_;
    KDL::Chain chain_;
    std::unique_ptr<KDL::ChainIkSolverPos_LMA> ik_solver_;
    KDL::JntArray q_; 
    
};
#endif // POINT_TO_OBJECT