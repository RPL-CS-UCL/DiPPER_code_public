 #include <pluginlib/class_list_macros.h>

 #include "diffusion_2d_planner/diffusion_planner.h"
//  planner service
 #include "diffusion_2d_planner/planner.h"

 #include <cstdlib>

 //register this planner as a BaseGlobalPlanner plugin
 PLUGINLIB_EXPORT_CLASS(global_planner::Diffusion2DPlanner, nav_core::BaseGlobalPlanner)

 using namespace std;

 //Default Constructor
 namespace global_planner {

 Diffusion2DPlanner::Diffusion2DPlanner (){

 }

 Diffusion2DPlanner::Diffusion2DPlanner(std::string name, costmap_2d::Costmap2DROS* costmap_ros){
   initialize(name, costmap_ros);
 }


 void Diffusion2DPlanner::initialize(std::string name, costmap_2d::Costmap2DROS* costmap_ros){
    //ros::init("neural_a_star_planner");
    costmap_ros_ = costmap_ros;

 }

 bool Diffusion2DPlanner::makePlan(const geometry_msgs::PoseStamped& start, const geometry_msgs::PoseStamped& goal,  std::vector<geometry_msgs::PoseStamped>& plan ){
    ROS_WARN("This planner has already been initialized... doing nothing");

    ROS_DEBUG("Got a start: %.2f, %.2f, and a goal: %.2f, %.2f", start.pose.position.x, start.pose.position.y, goal.pose.position.x, goal.pose.position.y);
    plan.clear();


    if(goal.header.frame_id != costmap_ros_->getGlobalFrameID()){
       ROS_ERROR("This planner as configured will only accept goals in the %s frame, but a goal was sent in the %s frame.", 
           costmap_ros_->getGlobalFrameID().c_str(), goal.header.frame_id.c_str());
       return false;
    }
    //std::cout << goal.header.frame_id << std::endl; 

    ros::NodeHandle n;
    ros::ServiceClient client = n.serviceClient<diffusion_2d_planner::planner>("diffusion_2d_planner");

    diffusion_2d_planner::planner srv;

    srv.request.start = start;
    srv.request.goal = goal;
    //plan.push_back(start);
    client.waitForExistence();
    if (client.call(srv))
    {
      ROS_INFO("Status: %d", srv.response.success);
    }
    else
    {
      ROS_ERROR("Failed to call planner service");
      return 1;
    }
    
    if (srv.response.success == false)
    {
      ROS_ERROR("Failed to replan, return to the old valid plan");
      
      // temp solution: return the old plan to prevent replanning
      plan = *plan_old;

      return true;
    }

    for (geometry_msgs::PoseStamped stamp : srv.response.path)
    {
      stamp.header.frame_id = "map";

      plan.push_back(stamp);


      //std::cout << stamp.pose.position.x << std::endl;
      //std::cout << stamp.pose.orientation.x << stamp.pose.orientation.y << stamp.pose.orientation.z << std::endl;
      //std::cout << stamp.header.frame_id << std::endl;
    }
    // make a copy of the plan and save it in plan_old
    *plan_old = plan;    

  return true;
 }
 };