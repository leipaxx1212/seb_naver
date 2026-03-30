#include <plan_manage/plan_manage.h>
#include <tf/tf.h>
#include <tools/tic_toc.hpp>
#include <fstream>
#include <random>
#include <thread>
using namespace plan_manage;
using namespace std;
void PlanManager::init(ros::NodeHandle& nh, std::shared_ptr<se2_grid::SE2Grid> se2_grid_map, std::shared_ptr<se2_grid::SE2Grid> sdf_grid_map){
    vis_tool.reset(new visualization::Visualization(nh));
    config_.reset(new Config(nh));
    se2_grid_map_ = se2_grid_map;
    sdf_grid_map_ = sdf_grid_map;
    hasTarget = false;
    hasOdom = false;
    cudaWarmTimer = nh.createTimer(ros::Duration(0.01), &PlanManager::warm,this);
    vis_tool->registe<nav_msgs::Path>("/visualization/kinoPath");
    vis_tool->registe<nav_msgs::Path>("/visualization/AstarPath");
    vis_tool->registe<nav_msgs::Path>("/visualization/optTraj");
    vis_tool->registe<nav_msgs::Path>("/visualization/optTraj_kino");
    vis_tool->registe<visualization_msgs::MarkerArray>("/visualization/debugTraj");
    vis_tool->registe<nav_msgs::Path>("/visualization/NewTraj");
    vis_tool->registe<visualization_msgs::MarkerArray>("/visualization/waittoRefine");
    vis_tool->registe<visualization_msgs::MarkerArray>("/visualization/optArrowTraj");
    vis_tool->registe<visualization_msgs::MarkerArray>("/visualization/optArrowTraj2");
    vis_tool->registe<visualization_msgs::MarkerArray>("/visualization/start_goal");
    vis_tool->registe<decomp_ros_msgs::PolyhedronArray>("/visualization/sfc");
    vis_tool->registe<visualization_msgs::Marker>("/visualization/robot_once");  
    vis_tool->registe<visualization_msgs::Marker>("/visualization/robots_front_end");  
    vis_tool->registe<decomp_ros_msgs::PolyhedronArray>("/visualization/sfc_once");
    vis_tool->registe<nav_msgs::Path>("/visualization/refinedTraj2");
    vis_tool->registe<nav_msgs::Path>("/visualization/debugRefinedTraj2");
    vis_tool->registe<nav_msgs::Path>("/visualization/debugSe2Traj");
    vis_tool->registe<visualization_msgs::MarkerArray>("/visualization/arrowTraj");
    vis_tool->registe<sensor_msgs::PointCloud2>("/visualization/wapoints_nn");
    vis_tool->registe<nav_msgs::Path>("/visualization/refinedTraj_nn");
    vis_tool->registe<visualization_msgs::Marker>("/visualization/fullshapeTraj_nn");
    vis_tool->registe<sensor_msgs::PointCloud2>("/visualization/wapoints_kinoastar");
    vis_tool->registe<nav_msgs::Path>("/visualization/refinedTraj_kinoastar");
    vis_tool->registe<nav_msgs::Path>("/visualization/refinedTraj_dftpav");
    vis_tool->registe<visualization_msgs::Marker>("/visualization/fullshapeTraj_kinoastar");
    pieceTime = config_->pieceTime;
    kino_path_finder_.reset(new path_searching::KinoAstar);
    kino_path_finder_->init(config_, nh);  
    kino_path_finder_->intialMap(sdf_grid_map_);
    Eigen::Vector2d map_XY{config_->mapX, config_->mapY};
    trajCmdPub = nh.advertise<mpc_controller::DPtrajContainer>("/planner/dptrajectory", 1);  
}
void PlanManager::warm(const ros::TimerEvent &){
    return;
}
bool PlanManager::process(){
    if(!hasTarget){
        std::cout<<"No odom or target "<<" target "<<hasTarget<<" odom "<<hasOdom<<std::endl;
        return false;
    } 
    ROS_WARN("Triggering------------------------------------ we begin to plan a trajectory!");
    hasTarget = false;
    begin_time = ros::Time::now();
    vector<Eigen::Vector3d> sampleTraj;
    path_searching::KinoTrajData kino_trajs_;
    std::vector<Eigen::Vector3d> visKinoPath;

    kino_path_finder_->reset();
    Eigen::Vector4d iniFs, finFs;
    iniFs = start_state_;
    finFs = end_state_;

    // Project goal into local map if it lies outside (receding-horizon planning)
    {
        Eigen::Vector2d map_min, map_max;
        sdf_grid_map_->getMapRange(map_min, map_max);
        double margin = 0.5;
        // Skip planning if map not yet initialized (default-constructed SE2Grid has zero range)
        if ((map_max - map_min).norm() < 0.1) {
            ROS_WARN_THROTTLE(5.0, "SE2Grid map not yet initialized, skipping plan");
            return false;
        }
        bool goal_outside = finFs[0] < map_min[0]+margin || finFs[0] > map_max[0]-margin ||
                            finFs[1] < map_min[1]+margin || finFs[1] > map_max[1]-margin;
        if (goal_outside) {
            Eigen::Vector2d dir = (finFs.head(2) - iniFs.head(2));
            double dist = dir.norm();
            if (dist > 0.01) {
                dir /= dist;
                // Walk along direction until we hit the map boundary (minus margin)
                double reach_x = dir[0] > 0 ? (map_max[0]-margin - iniFs[0]) / dir[0]
                                             : (dir[0] < 0 ? (map_min[0]+margin - iniFs[0]) / dir[0] : 1e9);
                double reach_y = dir[1] > 0 ? (map_max[1]-margin - iniFs[1]) / dir[1]
                                             : (dir[1] < 0 ? (map_min[1]+margin - iniFs[1]) / dir[1] : 1e9);
                double t = std::min({reach_x, reach_y, dist}) * 0.90; // 90% of boundary dist
                t = std::max(t, 0.5); // at least 0.5m
                finFs[0] = iniFs[0] + dir[0] * t;
                finFs[1] = iniFs[1] + dir[1] * t;
                ROS_INFO("Goal projected from (%.1f,%.1f) to (%.1f,%.1f) [map range x:(%.1f,%.1f) y:(%.1f,%.1f)]",
                         end_state_[0], end_state_[1], finFs[0], finFs[1],
                         map_min[0], map_max[0], map_min[1], map_max[1]);
            }
        }

        // Always set terminal heading as approach direction toward the goal position.
        // RViz 2D Nav Goal arrows are often left at default yaw=0 (facing East) when users
        // just click without dragging, which forces unnatural paths for side/behind goals.
        // Using the approach direction gives KinoAstar the most natural terminal constraint.
        Eigen::Vector2d goal_dir = finFs.head(2) - iniFs.head(2);
        if (goal_dir.norm() > 0.1) {
            finFs[2] = atan2(goal_dir[1], goal_dir[0]);
        }
    }

    std::cout<<"start_state_ "<<start_state_.transpose()<<std::endl;
    std::cout<<"end_state_ "<<end_state_.transpose()<<std::endl;
    std::vector<Eigen::Vector4d> start_goal;
    start_goal.push_back(iniFs);
    start_goal.push_back(finFs);
    vis_tool->visualize_balls_wxx(start_goal, "/visualization/start_goal");
    double model_time;
    int status = kino_path_finder_->search(iniFs, Eigen::Vector2d::Zero(), finFs, model_time, true);
    if(status == 0){
        ROS_WARN("No path found!");
        return false;
    }
        
    std::vector<Eigen::Vector3d> ts = kino_path_finder_->getRoughSamples();
    sampleTraj.insert(sampleTraj.end(), ts.begin(), ts.end());
    kino_path_finder_->getKinoNode(kino_trajs_, sampleTraj);
    for(int i = 0; i < sampleTraj.size(); i++){
        Eigen::Vector3d pos;
        pos.head(2) = sampleTraj[i].head(2);
        pos[2] = 0.2;
        visKinoPath.push_back(pos);
    }
    vis_tool->visualize_path(visKinoPath, "/visualization/kinoPath");
    int segnum = kino_trajs_.size();    
    std::vector<int> refined_singuals; refined_singuals.resize(segnum);
    Eigen::VectorXd refined_rt;
    refined_rt.resize(segnum);
    std::vector<Eigen::MatrixXd> refined_inPs_container;
    refined_inPs_container.resize(segnum);
    std::vector<Eigen::Vector2d> refined_gearPos;
    std::vector<double> refined_angles; 
    refined_gearPos.resize(segnum - 1); refined_angles.resize(segnum - 1);
    double basetime = 0.0;
    std::vector<int> pnums;
    for(int i = 0; i < segnum; i++){
        double timePerPiece = pieceTime;
        path_searching::FlatTrajData kino_traj = kino_trajs_.at(i);
        refined_singuals[i] = kino_traj.singul;
        std::vector<Eigen::Vector3d> pts = kino_traj.traj_pts;
        int piece_nums;
        double initTotalduration = 0.0;
        for(const auto pt : pts){
            initTotalduration += pt[2];
        }
        piece_nums = std::max(int(initTotalduration / timePerPiece + 0.5),1);
        // Ensure minimum 2 pieces: with piece_nums=1 there are 0 interior waypoints
        // → only 2 optimization variables vs 56+ constraints → L-BFGS always fails for short goals.
        if (piece_nums < 2) piece_nums = 2;
        double dt = initTotalduration / piece_nums;
        refined_rt[i] = (initTotalduration / piece_nums);
        pnums.push_back(piece_nums);

        refined_inPs_container[i].resize(2, piece_nums - 1);
        for(int j = 0; j < piece_nums - 1; j++ ){
            double t = basetime + (j+1)*dt;
            Eigen::Vector3d pos = kino_path_finder_->evaluatePos(t);
            refined_inPs_container[i].col(j) = pos.head(2);
        }
        if(i >=1){
            Eigen::Vector3d pos = kino_path_finder_->evaluatePos(basetime);
            refined_gearPos[i-1] = pos.head(2);
            refined_angles[i-1] = pos[2];
        }
        basetime += initTotalduration;
    }
    // Early reject degenerate paths where any piece time is too small for the optimizer
    for (int i = 0; i < segnum; i++) {
        if (refined_rt[i] < 0.06) {
            ROS_WARN("Degenerate path: segment %d piece_time=%.4f <= gslar threshold, rejecting", i, refined_rt[i]);
            return false;
        }
    }

    // ---- Direct trajectory from KinoAstar samples (ALM optimizer bypassed) ----
    optTraj.Traj_container.clear();
    optTraj.etas.clear();
    optTraj.start_time = start_time_;

    const double tgt_speed = config_->vmax * 0.7;

    double seg_t = 0.0;
    for (int i = 0; i < segnum; i++) {
        path_searching::FlatTrajData kino_traj = kino_trajs_.at(i);
        double segDuration = 0.0;
        for (const auto& pt : kino_traj.traj_pts)
            segDuration += pt[2];

        // Sample waypoints: N+1 points for pnums[i] pieces
        int N = pnums[i];
        double dt = segDuration / N;
        std::vector<Eigen::Vector2d> wpts;
        wpts.reserve(N + 1);
        for (int j = 0; j <= N; j++) {
            double t = seg_t + j * dt;
            Eigen::Vector3d p = kino_path_finder_->evaluatePos(t);
            wpts.push_back(p.head(2));
        }
        seg_t += segDuration;

        // Build piecewise-linear DpTrajectory
        std::vector<double> posDurs, tDurs;
        std::vector<PolyTrajOpt::CoefficientMat<2>> posCMats;
        std::vector<PolyTrajOpt::CoefficientMat<1>> tCMats;
        double cumArc = 0.0;
        for (int j = 0; j < N; j++) {
            Eigen::Vector2d p0 = wpts[j];
            Eigen::Vector2d p1 = wpts[j + 1];
            double L = (p1 - p0).norm();
            if (L < 1e-4) L = 1e-4;
            double T = L / tgt_speed;

            // posTraj piece: p(s_local) = p0 + (p1-p0)/L * s_local
            PolyTrajOpt::CoefficientMat<2> cm2;
            cm2.setZero();
            cm2.col(5) = p0;
            cm2.col(4) = (p1 - p0) / L;

            // tTraj piece: s(t_local) = cumArc + (L/T) * t_local
            PolyTrajOpt::CoefficientMat<1> cm1;
            cm1.setZero();
            cm1(0, 5) = cumArc;
            cm1(0, 4) = L / T;

            posDurs.push_back(L);
            tDurs.push_back(T);
            posCMats.push_back(cm2);
            tCMats.push_back(cm1);
            cumArc += L;
        }

        PolyTrajOpt::DpTrajectory dpTraj;
        dpTraj.posTraj = PolyTrajOpt::PolyTrajectory<2>(posDurs, posCMats);
        dpTraj.tTraj   = PolyTrajOpt::PolyTrajectory<1>(tDurs, tCMats);
        optTraj.Traj_container.push_back(dpTraj);
        optTraj.etas.push_back(refined_singuals[i]);
    }

    double traj_arc = optTraj.getTotalArc();
    double traj_dur = optTraj.getTotalDuration();
    ROS_WARN_STREAM("Direct traj arc: " << traj_arc << " dur: " << traj_dur);
    return true;
}
void PlanManager::publishSimTraj2Controller() {
    {
        trajmsg.start_time.fromSec(optTraj.start_time);
        trajmsg.traj_container.clear();
        trajmsg.reverse.clear();
        for(int i = 0; i < optTraj.getSegNum(); i++){
            int singual = optTraj.etas[i];
            mpc_controller::PolyTrajAC trajSegment;
            for(int j = 0; j < optTraj.Traj_container[i].getPieceNum(); j++){
                mpc_controller::SinglePolyAC piece;
                piece.dt = optTraj.Traj_container[i].tTraj[j].getDuration();
                piece.ds = optTraj.Traj_container[i].posTraj[j].getDuration();
                Eigen::Matrix<double, 2, 6> c = optTraj.Traj_container[i].posTraj[j].getCoeffMat();
                Eigen::Matrix<double, 1, 6> c1 = optTraj.Traj_container[i].tTraj[j].getCoeffMat(); 
                for (int k=0; k<6; k++)
                {
                    piece.coef_x.push_back(c(0, k));
                    piece.coef_y.push_back(c(1, k));
                    piece.coef_s.push_back(c1(0, k));
                }
                trajSegment.trajs.push_back(piece);
            }
            trajmsg.traj_container.push_back(trajSegment);
            if(singual > 0) trajmsg.reverse.push_back(false);
            else trajmsg.reverse.push_back(true);
        }
        trajCmdPub.publish(trajmsg);
    }
}
void PlanManager::setInitStateAndInput(const Eigen::Vector4d& state, const double& start_time)
{
  start_state_ = state;
  start_time_ = start_time;
  Eigen::Vector2d init_ctrl(0.0, 0.0);
  start_ctrl_ = init_ctrl;
}
void PlanManager::setTrajStartTime(const double& traj_start_time)
{
  start_time_ = traj_start_time;
}
void PlanManager::setParkingEnd(Eigen::Vector4d end_pt){
    end_state_ = end_pt;
    hasTarget = true;
}
bool PlanManager::getPredictState(const double pre_t, Eigen::Vector4d& state){
    double t = pre_t - optTraj.start_time;
    if(optTraj.Traj_container.empty() || t > optTraj.getTotalDuration()){
        std::cout<<"No trajectory"<<std::endl;
        return false;
    }
    state.head(2) = optTraj.getPos(t);
    state(2) = optTraj.getYaw(t);
    state(3) = optTraj.getVelItem(t);
    return true;
}