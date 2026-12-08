#include <point_to_object/point_to_object.h>

PointToObject::PointToObject() : Node("point_to_object")
{
    // remember wxyz
    ee_orientation_ = Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0);

    // setup subscriber for robot description
    robot_description_sub_ = this->create_subscription<std_msgs::msg::String>(
        "robot_description", 
        rclcpp::QoS(rclcpp::KeepLast(1)).durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL),
        std::bind(&PointToObject::robotDescriptionCallback, this, std::placeholders::_1));

    K_ = (cv::Mat_<double>(3, 3) <<
        1000.0, 0.0,    640.0,
        0.0,    1000.0, 360.0,
        0.0,    0.0,    1.0);

    D_ = cv::Mat::zeros(5, 1, CV_64F);

    T_b_c_ = KDL::Frame(
        KDL::Rotation::RPY(M_PI, 0, 0),
        KDL::Vector(0, 0, 1.0));
}

void PointToObject::initMoveGroup()
{
    // initialize movegroup
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
            shared_from_this(), "rv_3s_arm"); 

    move_group_->setMaxVelocityScalingFactor(0.5);
    move_group_->setMaxAccelerationScalingFactor(0.5);
}

void PointToObject::moveToLocation()
{
    // Load image from file
    std::string package_path =
        ament_index_cpp::get_package_share_directory(
            "point_to_object");

    std::string filename = package_path + "/images/takehome16_image.png";

    cv::Mat image = cv::imread(filename);

    // Find centroid in pixels u_c, v_c
    std::vector<cv::Point2d> centroid = findCentroid(image);

    // Find centroid location in robot base frame
    KDL::Vector puck_center_in_b = pixelToBase(centroid);

    RCLCPP_INFO(this->get_logger(), "Center location in robot base frame: x = %0.4f m, y = %0.4f m, z = %0.4f m", puck_center_in_b[0], puck_center_in_b[1], Z_b_);

    auto goal_position = KDL::Vector(puck_center_in_b[0], puck_center_in_b[1], 0.65);

    solveIKAndMoveRobot(goal_position);
}

std::vector<cv::Point2d> PointToObject::findCentroid(const cv::Mat & image)
{
    // convert to HSV
    cv::Mat hsv;
    cv::cvtColor(image, hsv, cv::COLOR_BGR2HSV);
    
    // Convert to a mask (black and white image where white = desired color, black = all other colors)
    cv::Mat mask;
    cv::inRange(hsv, lower_limit_, upper_limit_, mask);

    // Find Contours
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    // initialize the centroid
    std::vector<cv::Point2d> centroid = {{0,0}};

    // Check if contours were found
    if (contours.size() == 0) // No contours found
    {
        RCLCPP_INFO(this->get_logger(), "No object found");
        return centroid;
    }
    else
    {
        // Find largest contour
        int largest_index = 0;
        double max_area = 0.0;
        for (int i = 0; i < contours.size(); i++) 
        {
            double area = cv::contourArea(contours[i]);
            if (area > max_area) {
                max_area = area;
                largest_index = i;
            }
        }
        
        if (max_area < 300) // filter out small contours
        {
            RCLCPP_INFO(this->get_logger(), "No object found");
            return centroid;
        }
        else 
        {
            // Find centroid of contour
            cv::Moments M = cv::moments(contours[largest_index]);

            // Prevent division by zero errors
            if (M.m00 != 0.0)
            {
                // Calculate center in pixel coordinates
                double u = M.m10 / M.m00;
                double v = M.m01 / M.m00;
                
                centroid = {{u,v}};

                RCLCPP_INFO(this->get_logger(), "Found puck at u = %0.4f px, v = %0.4f px", u, v);
            }
        }
    }

    return centroid;
}

KDL::Vector PointToObject::pixelToBase(const std::vector<cv::Point2d> & centroid)
{
    std::vector<cv::Point2d> normalized;

    cv::undistortPoints(centroid, normalized, K_, D_);

    // Calculate a
    KDL::Vector a = T_b_c_.M * KDL::Vector(
        normalized[0].x,
        normalized[0].y,
        1.0);

    // Get camera translation
    KDL::Vector t = T_b_c_.p;

    // Solve for depth in camera frame
    double Z_c = (Z_b_ - t.z()) / a.z();

    // Solve for X and Y in robot base frame
    double X_b = Z_c * a.x() + t.x();
    double Y_b = Z_c * a.y() + t.y();

    auto p_b_puck = KDL::Vector(X_b, Y_b, Z_b_);

    return p_b_puck;
}

void PointToObject::solveIKAndMoveRobot(const KDL::Vector & position)
{
    if (ik_solver_ != nullptr)
    {
        KDL::JntArray q_init(chain_.getNrOfJoints());

        q_init(0) = 0.0; q_init(1) = 0.0; q_init(2) = M_PI/2.0; q_init(3) = 0.0; q_init(4) = 0.0; q_init(5) = 0.0;

        // Convert Eigen::Quaterniond to KDL::Rotation
        KDL::Rotation kdl_rotation = KDL::Rotation::Quaternion(
            ee_orientation_.x(), ee_orientation_.y(), ee_orientation_.z(), ee_orientation_.w()
        );

        // Construct the KDL::Frame
        KDL::Frame desired_ee_frame(kdl_rotation, position);
        
        int error = ik_solver_->CartToJnt(q_init, desired_ee_frame, q_);

        if (error == KDL::ChainIkSolverPos_LMA::E_NOERROR)
        {
            // copy the joint angles 
            std::copy(q_.data.begin(), q_.data.end(), target_joint_angs_.begin());

            // Move the robot 
            moveJoints();
        }
    }
}

bool PointToObject::moveJoints()
{
    // set movegroup to target joint angles
    move_group_->setJointValueTarget(target_joint_angs_);

    // if move plan succeeded, move robot
    if (move_group_->plan(plan_) == moveit::core::MoveItErrorCode::SUCCESS)
    {
        move_group_->execute(plan_);
        return true;
    }
    else // print error otherwise
    {
        RCLCPP_INFO(this->get_logger(), "Plan failed");
        return false;
    }
}

void PointToObject::robotDescriptionCallback(const std_msgs::msg::String& msg)
{
    // Construct KDL tree from URDF
    const std::string urdf = msg.data;
    kdl_parser::treeFromString(urdf, tree_);

    // Get kinematic chain of the robot
    tree_.getChain("base_link", "end_effector", chain_); 

    q_ = KDL::JntArray(chain_.getNrOfJoints());

    // Create IK solver
    ik_solver_ = std::make_unique<KDL::ChainIkSolverPos_LMA>(chain_);
}

int main(int argc, char** argv)
{
    // initialize the node
    rclcpp::init(argc, argv);
    
    // create instance of class
    auto node = std::make_shared<PointToObject>();
    rclcpp::sleep_for(std::chrono::seconds(1));
    
    node->initMoveGroup();
    rclcpp::sleep_for(std::chrono::seconds(1));

    rclcpp::spin_some(node);

    node->moveToLocation();

    rclcpp::shutdown();
    return 0;
}