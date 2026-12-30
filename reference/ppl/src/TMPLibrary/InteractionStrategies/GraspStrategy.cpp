#include "GraspStrategy.h"

#include "Behaviors/Agents/Coordinator.h"

#include "TMPLibrary/ActionSpace/ActionSpace.h"
#include "TMPLibrary/ActionSpace/Interaction.h"
#include "TMPLibrary/ActionSpace/FormationCondition.h"
#include "TMPLibrary/ActionSpace/MotionCondition.h"
#include "TMPLibrary/Solution/Plan.h"

#ifdef PPL_USE_URDF
  #include "MPProblem/Robot/Kinematics/ur_kin.h"
  #include "MPProblem/Robot/Kinematics/gantry_kin.h"
#endif
/*----------------------- Construction -----------------------*/

GraspStrategy::
GraspStrategy() {
  this->SetName("GraspStrategy");
}

GraspStrategy::
GraspStrategy(XMLNode& _node) : IndependentPaths(_node) {
  this->SetName("GraspStrategy");

  m_objectSMLabel = _node.Read("objectSMLabel",true, "",
                    "SamplerMethod used to create object pose samples.");
  m_objectVCLabel = _node.Read("objectVCLabel", true, "",
                    "ValidityChecker used to check object samples.");
  m_maxAttempts = _node.Read("maxAttempts", false, 100, 1, MAX_INT,
                  "Max number of attempts to get a valid pose sample.");
  m_physicalDemo = _node.Read("physicalDemo",false,m_physicalDemo,
          "Flag to add extra constraints for clean physical demo.");
}

GraspStrategy::
~GraspStrategy() {}

/*------------------------ Interface -------------------------*/

bool
GraspStrategy::
operator()(Interaction* _interaction, State& _start) {

  auto problem = this->GetPlan()->GetCoordinator()->GetRobot()->GetMPProblem();
  auto lib = this->GetMPLibrary();
  auto plan = this->GetPlan();
  auto coord = plan->GetCoordinator();
  auto as = this->GetTMPLibrary()->GetActionSpace();

  // Set all robots to virtual
  for(auto kv : coord->GetInitialRobotGroups()) {
    for(auto robot : kv.first->GetRobots()) {
      robot->SetVirtual(true);
    }
  } 

  // Set all involved robots back to non virtual
  for(auto kv : _start) {
    auto group = kv.first;
    for(auto robot : group->GetRobots()) {
      robot->SetVirtual(false);
    }
  }

  _interaction->Initialize();

  // Get initial conditions
  auto stages = _interaction->GetStages();

  if(m_debug) {
    std::cout << "Planning interaction: " << _interaction->GetLabel()
              << " with stages:" << std::endl;
    for(auto s : stages) {
      std::cout << "\t" << s << std::endl;
    }
    std::cout << " Initial State: " <<std::endl;
    for(auto kv : _start) {
      auto group = kv.first;
      auto pair = kv.second;
      auto rm = pair.first;
      auto vid = pair.second;

      std::cout << group->GetLabel() << " : ";
      if(!rm)
        std::cout << " null" << std::endl;
      else 
        std::cout << rm->GetVertex(vid) << std::endl;
    }
  } 

  // Check that there are at least 4 stages
  if(stages.size() < 3)
    throw RunTimeException(WHERE) << "Grasp sampling assumes at least 3 stages:"
                                     "\n\t0:Groups"
                                     "\n\t1:PreGrasp stages"
                                     "\n\t2:Grasp"
                                     "\n\t(Optional): PostGrasp stages"
                                  << std::endl;

  auto initialConditions = _interaction->GetStageConditions(stages[0]);

  // Assign roles
  AssignRoles(_start,initialConditions);

  std::string allRobotsLabel;
  std::vector<Robot*> allRobots;

  // Grab object robot models
  std::vector<Robot*> objects;
  std::string allObjectsLabel;

  // Construct initial groups
  std::unordered_map<Robot*,RobotGroup*> initialGroups;

  auto originalStart = _start;

  for(auto kv : _start) {
    auto group = kv.first;
    for(auto r : group->GetRobots()) {

      initialGroups[r] = group;

      // Save object robots
      if(r->GetMultiBody()->IsPassive()) {
        // Add obj to set of all objects
        objects.push_back(r);
        allObjectsLabel += "::"+r->GetLabel();
      }
      else  {
        // Add manip to set of all robots
        allRobots.push_back(r);
        allRobotsLabel += "::"+r->GetLabel();
      }
    }
  }

  auto objGroup = problem->AddRobotGroup(objects,allObjectsLabel);
  auto group = problem->AddRobotGroup(allRobots,allRobotsLabel);

  //TODO::Figure out where grasp stage is
  size_t graspStage = stages.size() - 3;
  for(size_t i = 1; i < graspStage; i++) {

    // Add composite groups to to grasp solution
    auto toStageSolution = _interaction->GetToStageSolution(stages[i+1]);
    toStageSolution->AddRobotGroup(objGroup);
    auto objGrm = toStageSolution->GetGroupRoadmap(objGroup);

    toStageSolution->AddRobotGroup(group);
    lib->SetMPSolution(toStageSolution);
    auto grm = toStageSolution->GetGroupRoadmap(group);

    // Get object placements
    std::map<Robot*,Cfg> objectPoses;
    std::set<RobotGroup*> sampledGroups;
    for(auto object : objects) {  
      Cfg objectPose(object);

      // Check if object placement is given
      auto initGroup = initialGroups[object];
      auto given = originalStart[initGroup];
      if(given.first) {
        auto gcfg = given.first->GetVertex(given.second);
        objectPose = gcfg.GetRobotCfg(object);
      }
      // If not, sample object pose
      else {
        bool passive = true;
        for(auto r : initGroup->GetRobots()) {
          passive = passive and r->GetMultiBody()->IsPassive();
        }
        if(!passive) {
          objectPose = SampleObjectPose(object,_interaction);
        }
        else if(sampledGroups.count(initGroup)) {
          continue;
        }
        else {
          auto stackPose = SampleObjectPoses(initGroup,_interaction);
          stackPose.ConfigureRobot();
          for(auto r : initGroup->GetRobots()) {
            objectPoses[r] = stackPose.GetRobotCfg(r);
          }
          sampledGroups.insert(initGroup);
        }
      }

      if(sampledGroups.count(initGroup))
        continue;

      objectPoses[object] = objectPose;
      objectPose.ConfigureRobot();
    }

    // Sample pregrasp joint angles
    auto eeFrames = ComputeEEFrames(_interaction,objectPoses,i);

    // Set all uninvolved robots to virtual
    /*for(auto& robot : problem->GetRobots()) {
      robot->SetVirtual(true);
    }
    for(auto& kv : _start) {
      for(auto robot : kv.first->GetRobots()) {
        robot->SetVirtual(false);
      }
    }
    */
    std::unordered_map<Robot*,Cfg> pregraspCfgs;
    for(auto kv : eeFrames) {
      auto cfg = ComputeManipulatorCfg(kv.first,kv.second);
      if(!cfg.GetRobot()) {
        if(m_debug) {
          std::cout << "Failed to find a valid grasp pose for " << kv.first->GetLabel() << std::endl;
        }
        m_roleMap.clear();
        // Set all robots to virtual
        for(auto kv : coord->GetInitialRobotGroups()) {
          for(auto robot : kv.first->GetRobots()) {
            robot->SetVirtual(false);
          }
        } 
      	return false;
      }

      SetEEDOF(_interaction,cfg,stages[i]);
      pregraspCfgs[kv.first] = cfg;
    }

    // Sample grasp joint angles
    auto nextStageEEFrames = ComputeEEFrames(_interaction,objectPoses,i+1);
    std::unordered_map<Robot*,Cfg> graspCfgs;
    for(auto kv : nextStageEEFrames) {
      auto cfg = ComputeManipulatorCfg(kv.first,kv.second);
      if(!cfg.GetRobot()) {
        // Set all uninvolved robots back to non virtual
        for(auto& robot : problem->GetRobots()) {
          if(robot.get() != plan->GetCoordinator()->GetRobot()) {
            robot->SetVirtual(false);
          }
        }
        return false;
      }
      SetEEDOF(_interaction,cfg,stages[i+1]);

      graspCfgs[kv.first] = cfg;
    }

    // Setup group cfgs
    GroupCfgType objGcfg(objGrm);
    for(auto kv : objectPoses) {
      objGcfg.SetRobotCfg(kv.first,std::move(kv.second));
    }

    GroupCfgType pregrasp(grm);
    for(auto kv : pregraspCfgs) {
      pregrasp.SetRobotCfg(kv.first,std::move(kv.second));
    }

    GroupCfgType grasp(grm);
    for(auto kv : graspCfgs) {
      grasp.SetRobotCfg(kv.first,std::move(kv.second));
    }

    // Get start constraints
    auto objVID = objGrm->AddVertex(objGcfg);
    auto preGraspVID = grm->AddVertex(pregrasp);
    State preGraspState;
    preGraspState[objGroup] = std::make_pair(objGrm,objVID);
    preGraspState[group] = std::make_pair(grm,preGraspVID);
    auto preGraspConstraints = GenerateConstraints(preGraspState);

    // Get goal constraints
    auto graspVID = grm->AddVertex(grasp);
    State graspState;
    graspState[objGroup] = std::make_pair(objGrm,objVID);
    graspState[group] = std::make_pair(grm,graspVID);
    auto graspConstraints = GenerateConstraints(graspState);


    // // Path Constraints
    // std::unordered_map<Robot*, Constraint*> pathConstraints;
    // for(auto kv : graspConstraints) {
    //   auto robot = kv.first;
    //   if(robot->GetMultiBody()->IsPassive()) {
    //     auto c = kv.second;
    //     auto boundary = std::unique_ptr<CSpaceBoundingBox>(
    //                           new CSpaceBoundingBox(c->GetBoundary()->GetDimension()));

    //     std::vector<std::pair<double,double>> bbx;

    //     for(size_t i = 0; i < c->GetBoundary()->GetDimension(); i++) {
    //       if(i == 2) {
    //         bbx.emplace_back(0,0.5);
    //       }
    //       else {
    //         auto range = c->GetBoundary()->GetRange(i);
    //         std::cout << range.min << " >>> " << range.max << std::endl;
    //         bbx.emplace_back(range.min,range.max);
    //       }
    //     }
    //     boundary->ResetBoundary(bbx,0);
    //     auto constraint = new BoundaryConstraint(robot,std::move(boundary));
    //     pathConstraints[robot] = constraint;
    //   }
    //   else {
    //     auto boundary = std::unique_ptr<CSpaceBoundingBox>(
    //                           new CSpaceBoundingBox(6));

    //     std::vector<std::pair<double,double>> bbx;

    //     for(size_t i = 0; i < 6; i++) {
    //       bbx.emplace_back(-1,1);
    //     }
    //     boundary->ResetBoundary(bbx,0);
    //     auto constraint = new BoundaryConstraint(robot,std::move(boundary));
    //     pathConstraints[robot] = constraint;
    //   }
    // }


    // Set active formations for grasp planning problem
    auto startConditions = _interaction->GetStageConditions(stages[0]);
    SetActiveFormations(startConditions,toStageSolution);

    // Create grasp planning tasks
    auto graspTasks = GenerateTasks(startConditions,
        preGraspConstraints,
        graspConstraints);

    // if(_interaction->IsReverse()) {
    //   for(auto graspTask : graspTasks) {
    //     std::cout << "Set reverse tasks" << std::endl;
    //     graspTask->SetIsReverse(true);
    //     std::cout << "Res: " << graspTask->IsReverse() << std::endl;
    //   }
    // }

    _interaction->SetToStageTasks(stages[i+1],graspTasks);

    // Configure objects as static robots
    std::set<Robot*> staticRobots;  
    for(auto obj : objects) {
      staticRobots.insert(obj);
    }

    ConfigureStaticRobots(staticRobots,preGraspState);
    std::cout << "pre grasp grm size: " << grm->Size() << std::endl;
    for(size_t vid = 0 ; vid < grm->Size() ; vid++) {
      std::cout << "\t" << vid << ": " << grm->GetVertex(vid).PrettyPrint() << std::endl;
    }

    auto toGraspPaths = PlanMotions(graspTasks,toStageSolution,
        "PlanInteraction::"+_interaction->GetLabel()+"::To"+stages[i+1],
        staticRobots,preGraspState);

    std::cout << "post grasp grm size: " << grm->Size() << std::endl;
    for(size_t vid = 0 ; vid < grm->Size() ; vid++) {
      std::cout << "\t" << vid << ": " << grm->GetVertex(vid).PrettyPrint() << std::endl;
    }

    // std::cout << "Path: " << std::endl;
    // for(auto path : toGraspPaths) {
    //   std::cout << "robot: " << path->GetRobot()->GetLabel() << std::endl;
    //   for(auto cfg : path->FullCfgs(lib)) {
    //   std::cout << cfg.PrettyPrint() << std::endl;
    // }
    // }

    ResetStaticRobots(staticRobots);

    // Check if valid solution was found
    if(toGraspPaths.empty()) {
      m_roleMap.clear();
      // Set all uninvolved robots back to non virtual
      for(auto& robot : problem->GetRobots()) {
        if(robot.get() != plan->GetCoordinator()->GetRobot()) {
          robot->SetVirtual(false);
        }
      }
      return false;
    }

    // Save plan information
    _interaction->SetToStagePaths(stages[i+1],toGraspPaths);

    /*if(i+1 == graspStage) {
      _start = InterimState(_interaction,stages[i+1],stages[i+1],toGraspPaths);
      m_roleMap.clear();
      return true;
    }
    else */
    _start = InterimState(_interaction,stages[i+1],stages[i+2],toGraspPaths);
    
    std::cout << "Stage Result: " << stages[i] << std::endl;
    for(auto kv : _start) {
      std::cout << "robot: " << kv.first->GetLabel() << " " << kv.second.first->GetVertex(kv.second.second).PrettyPrint() << std::endl;
    }
  }

  // Compute to post grasp path
  
  // Configure to stage solution
  auto toStageSolution = _interaction->GetToStageSolution(stages[graspStage+1]);
 
  // Configure start constraints from previous stage path end
  auto startConstraints = GenerateConstraints(_start); 

  // Get object placements
  std::map<Robot*,Cfg> objectPoses;
  for(auto object : objects) {  
    Cfg objectPose(object);

    // Check if object placement is given
    auto initGroup = initialGroups[object];
    auto given = originalStart[initGroup];
    auto gcfg = given.first->GetVertex(given.second);
    objectPose = gcfg.GetRobotCfg(object);

    objectPoses[object] = objectPose;
    objectPose.ConfigureRobot();
  }

  /*
  // Set all uninvolved robots to virtual
  for(auto& robot : problem->GetRobots()) {
    robot->SetVirtual(true);
  }
  for(auto& kv : _start) {
    for(auto robot : kv.first->GetRobots()) {
      robot->SetVirtual(false);
    }
  }
  */

  // Compute goal pose for robot based of transform and initial object pose
  auto nextStageEEFrames = ComputeEEFrames(_interaction,objectPoses,graspStage+1);
  std::unordered_map<Robot*,std::unique_ptr<CSpaceConstraint>> constraintMap;
  for(auto kv : nextStageEEFrames) {
    auto robot = kv.first;
    auto cfg = ComputeManipulatorCfg(robot,kv.second);
    if(!cfg.GetRobot()) {
      if(m_debug) {
        std::cout << "Failed to find a valid grasp pose for " << kv.first->GetLabel() << std::endl;
      }
      m_roleMap.clear();
      // Set all uninvolved robots back to non virtual
      for(auto& robot : problem->GetRobots()) {
        if(robot.get() != plan->GetCoordinator()->GetRobot()) {
          robot->SetVirtual(false);
        }
      }
      return false;
    }

    // auto cfgCopy = cfg;
    // std::vector<double> data(cfg.DOF());
    // data[0] = 
    // cfg.SetData()

    std::cout << "Robot Cfg: " << cfg.PrettyPrint() << std::endl;

    SetEEDOF(_interaction,cfg,stages[graspStage]);

    // auto data = cfg.GetData();
    // std::reverse(data.begin(), data.end());
    // cfg.SetData(data);

    constraintMap[robot] = std::unique_ptr<CSpaceConstraint>(new CSpaceConstraint(robot,cfg));
  }
  
  // Sample group cfg from robot goal pose
  // Assuming one active robot per group for now
  State goal;
  for(auto kv : _start) {
    auto group = kv.first;
    auto rm = kv.second.first;
    rm->SetAllFormationsInactive();
    for(auto f : rm->GetVertex(kv.second.second).GetFormations()) {
      rm->AddFormation(f);
    }

    // Identify active robot
    Robot* active = nullptr;
    Robot* passive = nullptr;
    for(auto robot : group->GetRobots()) {
      if(robot->GetMultiBody()->IsPassive()) {
        passive = robot;
      }
      else {
        active = robot;
      }
    }

    GroupCfgType gcfg(rm);
    if(active) {
      std::cout << "Genearte Formation Constraint " << active->GetLabel() << std::endl;
      std::cout << constraintMap[active]->GetBoundary()->GetCenter() << std::endl;
      gcfg.GetRandomGroupCfg(constraintMap[active]->GetBoundary());
      std::cout << "Resulting gcfg: " << gcfg.PrettyPrint() << std::endl;
      auto vid = rm->AddVertex(gcfg);
      goal[group] = std::make_pair(rm,vid);
      std::cout << "Done! \n\n" << std::endl;
    }
    else if(passive) {
      goal[group] = _start[group];
    }
  }

  // Convert group cfg to goal constraints
  auto goalConstraints = GenerateConstraints(goal); 

  // Create tasks from constraints
  auto startConditions = _interaction->GetStageConditions(stages[graspStage]);
  auto tasks = GenerateTasks(startConditions,startConstraints,goalConstraints);
    
  // if(_interaction->IsReverse()) {
  //   for(auto task : tasks) {
  //     std::cout << "Set reverse tasks" << std::endl;
  //     task->SetIsReverse(true);
  //     std::cout << "Res: " << task->IsReverse() << std::endl;
  //   }
  // }
  
  _interaction->SetToStageTasks(stages[graspStage+1],tasks);

  /*
  // Set all uninvolved robots to virtual
  for(auto& robot : problem->GetRobots()) {
    robot->SetVirtual(true);
  }
  for(auto& kv : _start) {
    for(auto robot : kv.first->GetRobots()) {
      robot->SetVirtual(false);
    }
  }
  */

  // Grab all static robots from conditions and pass to PlanMotions
  std::set<Robot*> staticLiftRobots;
  for(auto c : startConditions) {
    auto f = dynamic_cast<FormationCondition*>(as->GetCondition(c));
    if(!f or !f->IsStatic())
      continue;

    for(auto role : f->GetRoles()) {
      auto r = m_roleMap[role];
      staticLiftRobots.insert(r);
    }
  }

  // Plan path
  // auto grm = toStageSolution->GetGroupRoadmap(group);
  // std::cout << "2 pre grasp grm size: " << grm->Size() << std::endl;
  // for(size_t vid = 0 ; vid < grm->Size() ; vid++) {
  //   std::cout << "\t" << vid << ": " << grm->GetVertex(vid).PrettyPrint() << std::endl;
  // }

  auto paths = PlanMotions(tasks,toStageSolution,
      "PlanInteraction::"+_interaction->GetLabel()+"::To"+stages[graspStage+1],
      staticLiftRobots,_start);

  // std::cout << "2 post grasp grm size: " << grm->Size() << std::endl;
  // for(size_t vid = 0 ; vid < grm->Size() ; vid++) {
  //   std::cout << "\t" << vid << ": " << grm->GetVertex(vid).PrettyPrint() << std::endl;
  // }

  // std::cout << "Path: " << std::endl;
  // for(auto path : paths) {
  //   std::cout << "robot: " << path->GetRobot()->GetLabel() << std::endl;
  //   for(auto cfg : path->FullCfgs(lib)) {
  //     std::cout << cfg.PrettyPrint() << std::endl;
  //   }
  // }


  size_t delay = _interaction->GetDelay(stages[graspStage+1]);
  if(delay > 0) {
    for(auto path : paths) {
      auto pair = path->VIDsWaiting();
      auto vids = pair.first;
      auto wait = pair.second;
      if(wait.empty()) {
        auto last = vids.back();
        std::vector<size_t> add(delay,last);
        *path += add;
        path->SetTimeSteps(path->TimeSteps() + delay);
      }
      else {
        wait = std::vector<size_t>(vids.size(),0);
        wait[wait.size()-1] += delay;
        path->SetWaitTimes(wait);
      }
    }
  }


  // Set all uninvolved robots back to non virtual
  for(auto& robot : problem->GetRobots()) {
    if(robot.get() != plan->GetCoordinator()->GetRobot()) {
      robot->SetVirtual(false);
    }
  }

  // Check if valid solution was found
  if(paths.empty()) {
    m_roleMap.clear();
    return false;
  }

  // Save plan information
  _interaction->SetToStagePaths(stages[graspStage+1],paths);

  _start = InterimState(_interaction,stages[graspStage+2],stages[graspStage+1],paths);


  std::cout << "Stage Result: Final" << std::endl;
  for(auto kv : _start) {
    std::cout << "robot: " << kv.first->GetLabel() << " " << kv.second.first->GetVertex(kv.second.second).PrettyPrint() << std::endl;
  }
  m_roleMap.clear();
  m_objectPoseTasks.clear();

  return true;
}


/*--------------------- Helper Functions ---------------------*/

void
GraspStrategy::
AssignRoles(const State& _state, const std::vector<std::string>& _conditions) {

  // If no start state, filter out motion conditions
  bool validStart = true;
  for(auto kv : _state) {
    if(!kv.second.first or kv.second.second == MAX_UINT) {
      validStart = false;
      break;
    }
  }

  std::vector<std::string> filteredConditions;
  if(!validStart) {
    for(auto condition : _conditions) {
      auto c = this->GetTMPLibrary()->GetActionSpace()->GetCondition(condition);
      std::cout << c->GetLabel() << std::endl;
      auto m = dynamic_cast<MotionCondition*>(c);
      if(!m) 
        filteredConditions.push_back(condition);
    }
    // Assign roles from filtered conditions
    InteractionStrategyMethod::AssignRoles(_state,filteredConditions);
  }
  else {
    InteractionStrategyMethod::AssignRoles(_state,_conditions);
  }
}

Cfg
GraspStrategy::
SampleObjectPose(Robot* _object, Interaction* _interaction) {

  auto library = this->GetMPLibrary();
  auto problem = _object->GetMPProblem();
  auto env = problem->GetEnvironment();
  const auto& surfaces = env->GetTerrains().at(_object->GetCapability());
 
  // Sample a stable object pose
  for(size_t i = 0; i < m_maxAttempts; i++) {

    // Create task for object pose
    auto task = std::unique_ptr<MPTask>(new MPTask(_object));
    m_objectPoseTasks.push_back(std::move(task));
    library->SetTask(m_objectPoseTasks.back().get());

    // Grab a random surface boundary
    size_t index = LRand() % surfaces.size();
    const auto& surface = surfaces[index];
    
    const auto& boundaries = surface.GetBoundaries();
    index = LRand() % boundaries.size();
    auto boundary = boundaries[index].get();

    // Sample within the surface boundary
    std::vector<Cfg> samples;
    auto sm = this->GetMPLibrary()->GetSampler(m_objectSMLabel);
    sm->Sample(1,1,boundary,std::back_inserter(samples));

    if(samples.empty())
      continue;

    auto cfg = samples[0];

    // Check if sample is valid
    auto vc = library->GetValidityChecker(m_objectVCLabel);
    if(vc->IsValid(cfg,this->GetNameAndLabel() + "::" + _interaction->GetLabel()))
      return cfg;
  }

  return Cfg(nullptr);
}

GraspStrategy::GroupCfgType
GraspStrategy::
SampleObjectPoses(RobotGroup* _group, Interaction* _interaction) {

  // Identify leader
  Robot* leader = nullptr;
  auto as = this->GetTMPLibrary()->GetActionSpace();
  auto stages = _interaction->GetStages();
  auto pregraspConditions = _interaction->GetStageConditions(stages[0]);
  for(auto condition : pregraspConditions) {
    auto f = dynamic_cast<FormationCondition*>(as->GetCondition(condition));
    if(!f)
      continue;

    for(auto label : f->GetRoles()) {
      auto info = f->GetRoleInfo(label);
      if(info.referenceRole != "")
        continue;

      leader = m_roleMap[label];
      break;
    }

    if(leader)
      break;
  }

  // Sample pose
  std::map<Robot*,const Boundary*> boundaryMap;
  auto envBoundary = this->GetMPProblem()->GetEnvironment()->GetBoundary();
  for(auto r : _group->GetRobots()) {
    if(r == leader)
      continue;

    boundaryMap[r] = envBoundary;
  }

  auto sm = this->GetMPLibrary()->GetSampler(m_smLabel);
  for(size_t i = 0; i < m_maxAttempts; i++) {
    // Sample pose for leader
    auto base = SampleObjectPose(leader,_interaction);

    // If base has no robot, then we have exceeded max attempts for finding the base location
    if(!base.GetRobot())
      return GroupCfgType();

    // Update boundary map
    auto leaderBoundary = new CSpaceBoundingBox(base.DOF());
    leaderBoundary->ShrinkToPoint(base);
    boundaryMap[leader] = leaderBoundary;

    // Sample group cfg for boundary
    std::vector<GroupCfgType> samples;
    sm->Sample(1,1,boundaryMap,std::back_inserter(samples));

    delete leaderBoundary;

    // Check if it is valid and either return or continue
    if(samples.empty())
      continue;

    return samples[0];
  }

  return GroupCfgType();
}

Transformation
GraspStrategy::
ComputeEEWorldFrame(const Cfg& _objectPose, const Transformation& _transform) {

  _objectPose.ConfigureRobot();
  std::cout << "\t\tCompute EE World Frame: " << _objectPose.PrettyPrint() << std::endl;

  auto base = _objectPose.GetRobot()->GetMultiBody()->GetBase();
  auto baseFrame = base->GetWorldTransformation();  

  //auto translation = (-_transform).rotation() * baseFrame.translation() + _transform.translation();
  //auto rotation = (-_transform).rotation() * baseFrame.rotation();
  //return Transformation(translation,rotation);

  return baseFrame * _transform;
}

std::unordered_map<Robot*,Transformation>
GraspStrategy::
ComputeEEFrames(Interaction* _interaction, std::map<Robot*,Cfg>& objectPoses, size_t _stage) {
  std::cout << "\n" << "Compute EE Frames" << std::endl;
  auto as = this->GetTMPLibrary()->GetActionSpace();
  auto stages = _interaction->GetStages();

  std::unordered_map<Robot*,Transformation> eeFrames;

  auto pregraspConditions = _interaction->GetStageConditions(stages[_stage]);
  for(auto condition : pregraspConditions) {
    auto f = dynamic_cast<FormationCondition*>(as->GetCondition(condition));
    if(!f)
      continue;
    for(auto role : f->GetRoles()) {
      auto robot = m_roleMap[role];
      if(!robot->GetMultiBody()->IsPassive())
        continue;
      std::cout << "\t" << role << std::endl;
      const auto& roleInfo = f->GetRoleInfo(role); 
      Transformation transform = roleInfo.transformation;
      Cfg cfg = objectPoses[robot];
      cfg.ConfigureRobot();
      std::cout << "\ttransform: " << transform << std::endl;
      std::cout << "\tcfg: " << cfg.PrettyPrint() << std::endl;
      auto frame = ComputeEEWorldFrame(cfg, -transform);
      std::cout << "\tEE Frame: " << frame << std::endl;
      
      auto refRobot = m_roleMap[roleInfo.referenceRole];
      // Check that refRobot is active
      if(!refRobot or refRobot->GetMultiBody()->IsPassive())
        continue;

      std::cout << "\trefRobot: " << refRobot->GetLabel() << std::endl;

      auto refBase = refRobot->GetMultiBody()->GetBase();
      auto refBaseTransformation = refBase->GetWorldTransformation();

      std::cout << "\tbase Transformation translation: " << refBaseTransformation.translation() << std::endl;
      std::cout << "\tbase Transformation rotation: " << refBaseTransformation.rotation() << std::endl;

      // Current have to rotate base of ur5e bc of weird urdf stuff, but it messes up this calculation
      if(m_doctorBaseOrientation)
        refBaseTransformation = Transformation(refBaseTransformation.translation());

      //auto translation = (-refBaseTransformation).rotation() * frame.translation() + (-refBaseTransformation).translation();
      auto translation = frame.translation() + (-refBaseTransformation).translation();
      auto rotation = (-refBaseTransformation).rotation() * frame.rotation();

      //auto translation = (-frame).rotation() * refBaseTransformation.translation() + (-frame).translation();
      //auto rotation = (-frame).rotation() * refBaseTransformation.rotation();

      auto eeFrame = Transformation(translation,rotation);
      eeFrames[refRobot] = eeFrame;
      std::cout << "\tResulting eeFrame: " << eeFrame << std::endl;
    }
  }

  return eeFrames;
}

Cfg
GraspStrategy::
ComputeManipulatorCfg(Robot* _robot, Transformation& _transform) {

  #ifdef PPL_USE_URDF

  /*
  auto coord = this->GetPlan()->GetCoordinator();
  for(auto kv : coord->GetInitialRobotGroups()) {
    for(auto robot : kv.first->GetRobots()) {
      robot->SetVirtual(true);
    }
  } 

  _robot->SetVirtual(false);
  */
  if(_robot->GetCapability().find("ur5e") != std::string::npos){  
    if(m_debug) {
      std::cout << "Computing IK for a UR5e. Other robots not currently supported. (GraspStrategy)" << std::endl;
    }

    //TODO::Convert transform to individual ur_kin format
  
    auto translation = _transform.translation();
    auto orientation = _transform.rotation().matrix();
  
    double* T = new double[16];
    double q_sols[8*6];
    // Point
    T[3] = translation[0];
    T[7] = translation[1];
    T[11] = translation[2];

    // Orientation matrix
    T[0] = orientation[0][0];
    T[1] = orientation[0][1];
    T[2] = orientation[0][2];

    T[4] = orientation[1][0];
    T[5] = orientation[1][1];
    T[6] = orientation[1][2];

    T[8] = orientation[2][0];
    T[9] = orientation[2][1];
    T[10] = orientation[2][2];

    T[12] = 0;
    T[13] = 0;
    T[14] = 0;
    T[15] = 1;


    if(m_debug) {
      for(int i=0;i<4;i++) {
        for(int j=i*4;j<(i+1)*4;j++)
          printf("%1.3f ", T[j]);
        printf("\n");
      }
    }

    auto num_sols = ur_kinematics::inverse(T, q_sols);

    if(m_debug) {
      for(int i=0;i<num_sols;i++) 
        printf("%1.6f %1.6f %1.6f %1.6f %1.6f %1.6f\n", 
            q_sols[i*6+0], q_sols[i*6+1], q_sols[i*6+2], q_sols[i*6+3], q_sols[i*6+4], q_sols[i*6+5]);
    }
    
    //TODO::Validity check cfg and if invalid try the next solution

    auto vc = this->GetMPLibrary()->GetValidityChecker(m_vcLabel);

    for(int i = 0; i < num_sols; i++) {

      std::vector<double> data(_robot->GetMultiBody()->DOF()); //Should be 7

      data[0] =  q_sols[i*6+2]/PI; 
      data[1] =  0;
      data[2] =  q_sols[i*6+1]/PI;
      data[3] =  q_sols[i*6+0]/PI;
      data[4] =  q_sols[i*6+3]/PI;
      data[5] =  q_sols[i*6+4]/PI;
      data[6] =  q_sols[i*6+5]/PI;

      //TODO::Find base joint index
      const size_t baseJointIndex = 3;
      data[baseJointIndex] += _robot->GetBaseRotation();

      for(size_t j = 0; j < data.size(); j++) {
        if(j == 1)
          continue;

        if(data[j] > 1) {
          data[j] = -2 + data[j];
        }
      }

      Cfg cfg(_robot);
      cfg.SetData(data);

      if(vc->IsValid(cfg,this->GetNameAndLabel())) {

        /*
        for(auto kv : coord->GetInitialRobotGroups()) {
          for(auto robot : kv.first->GetRobots()) {
            robot->SetVirtual(false);
          }
        } 
        */
        if(m_debug)
          std::cout << cfg.PrettyPrint() << " valid." << std::endl;
        return cfg;
      }
      
      if(m_debug) 
        std::cout << cfg.PrettyPrint() << " invalid." << std::endl;
    }

    /*
    for(auto kv : coord->GetInitialRobotGroups()) {
      for(auto robot : kv.first->GetRobots()) {
        robot->SetVirtual(false);
      }
    } 
    */

    //if(num_sols == 0)
    return Cfg(nullptr);
  }
  else if(_robot->GetCapability().find("manip") != std::string::npos) {
    auto translation = _transform.translation();
    auto orientation = _transform.rotation().matrix();
  
    double* T = new double[16];
    double q_sols[4];
    // Point
    T[3] = translation[0];
    T[7] = translation[1];
    T[11] = translation[2];

    // Orientation matrix
    T[0] = orientation[0][0];
    T[1] = orientation[0][1];
    T[2] = orientation[0][2];

    T[4] = orientation[1][0];
    T[5] = orientation[1][1];
    T[6] = orientation[1][2];

    T[8] = orientation[2][0];
    T[9] = orientation[2][1];
    T[10] = orientation[2][2];

    T[12] = 0;
    T[13] = 0;
    T[14] = 0;
    T[15] = 1;


    // if(m_debug) {
    //   for(int i=0;i<4;i++) {
    //     for(int j=i*4;j<(i+1)*4;j++)
    //       printf("%1.3f ", T[j]);
    //     printf("\n");
    //   }
    // }

    gantry_kinematics::inverse(T, q_sols);

    auto vc = this->GetMPLibrary()->GetValidityChecker(m_vcLabel);

    std::vector<double> data(_robot->GetMultiBody()->DOF()); //Should be 3

    // data[0] =  0; 
    // data[1] =  q_sols[0]/PI;
    data[0] =  q_sols[0];
    data[1] =  q_sols[1];
    data[2] =  q_sols[2];
    // if(_robot->GetLabel().find("0") != std::string::npos) {
    //   data[0] -= 0.005;
    //   data[1] += 0.01;
    // }
    // if(_robot->GetLabel().find("1") != std::string::npos) {
    //   data[0] += 0.005;
    //   data[1] -= 0.01;
    // }

    if(_robot->GetLabel().find("0") != std::string::npos)
      data[2] -= 0.15;
    if(_robot->GetLabel().find("1") != std::string::npos)
      data[2] -= 0.17;


    Cfg cfg(_robot);
    cfg.SetData(data);

    if(vc->IsValid(cfg,this->GetNameAndLabel())) {
      if(m_debug)
        std::cout << cfg.PrettyPrint() << " valid." << std::endl;
      return cfg;
    }
    if(m_debug)
      std::cout << cfg.PrettyPrint() << " invalid." << std::endl;
    return Cfg(nullptr);
  }
  else{
    throw RunTimeException(WHERE) << "Unsupported Robot Name";
    return Cfg(nullptr);
  }

  #else

  throw RunTimeException(WHERE) << "IK not supported without ROS integration.";
  return Cfg(_robot);

  #endif

}

void
GraspStrategy::
SetEEDOF(Interaction* _interaction, Cfg& _cfg, const std::string& _stage) {
  
  Constraint* constraint = nullptr;
  auto as = this->GetTMPLibrary()->GetActionSpace();

  // Grap role
  std::string role;
  for(auto kv : m_roleMap) {
    if(kv.second == _cfg.GetRobot()) {
      role = kv.first;
      break;
    }
  }

  for(auto condition : _interaction->GetStageConditions(_stage)) {
    auto c = as->GetCondition(condition);
    auto m = dynamic_cast<MotionCondition*>(c);
    if(!m)
      continue;
    constraint = m->GetRoleConstraint(role);
    if(constraint)
      break;
  }

  // auto b = dynamic_cast<BoundaryConstraint*>(constraint);
  // auto boundary = b->GetBoundary();

  // if(_cfg.GetRobot()->GetCapability().find("ur5e") != std::string::npos){  
  //   for(size_t i = 0; i < _cfg.DOF(); i++) {
      
  //     auto range = boundary->GetRange(i);

  //     // Check if dof is ee 
  //     // TODO::temp assume ee dof is 1
  //     if(i == 1) {
  //       // Sample ee dof within boundary
  //       auto ee = range.Sample();
  //       _cfg[i] = ee;
  //     }
  //     else {
  //       // Ensure that cfg satisfies boundary
  //       if(!range.Contains(_cfg[i]))
  //         throw RunTimeException(WHERE) << "Sampled EE position does not satisfy condition constraint.";
  //     }
  //   }
  // }
  // else if(_cfg.GetRobot()->GetCapability().find("manip") != std::string::npos) {
  //   for(size_t i = 0; i < _cfg.DOF(); i++) {
      
  //     auto range = boundary->GetRange(i);

  //     // Check if dof is ee 
  //     // TODO::temp assume ee dof is 1
  //     if(i == 0) {
  //       // Sample ee dof within boundary
  //       auto ee = range.Sample();
  //       _cfg[i] = ee;
  //     }
  //     else {
  //       // Ensure that cfg satisfies boundary
  //       if(!range.Contains(_cfg[i])){
  //         if (m_debug) {
  //           std::cout << "interaction: " << _interaction->GetLabel() << std::endl;
  //           std::cout << "index: " << i << std::endl;
  //           std::cout << "range: " << range << std::endl;
  //           std::cout << "cfg: " << _cfg[i] << std::endl;
  //         }
  //         throw RunTimeException(WHERE) << "Sampled EE position does not satisfy condition constraint.";
  //       }
  //     }
  //   }
  // }
}
