#include <vtkSlicerROS2Config.h>
#include <vtkMRMLROS2RobotNode.h>
#include <vtkMRMLROS2RobotNodeInternals.h>

#include <vtkEventBroker.h>
#include <vtkMath.h>
#include <vtkTransform.h>
#include <vtkPointSet.h>
#include <vtkSTLReader.h>
#include <vtkOBJReader.h>
#include <vtkSphereSource.h>
#include <vtkCylinderSource.h>
#include <vtkCubeSource.h>
#include <vtkTransformFilter.h>
#include <vtksys/SystemTools.hxx>
#include "vtkAssImpConversion.h"

#include <vtkMRMLScene.h>
#include <vtkMRMLTransformNode.h>
#include <vtkMRMLLinearTransformNode.h>
#include <vtkMRMLModelNode.h>
#include <vtkMRMLModelDisplayNode.h>

#include <vtkMRMLROS2Utils.h>
#include <vtkMRMLROS2NodeNode.h>
#include <vtkMRMLROS2ParameterNode.h>
#include <vtkMRMLROS2Tf2LookupNode.h>

#include <regex>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <vtkMRMLROS2NodeInternals.h>
#if __has_include(<Eigen/Geometry>)
#include <Eigen/Geometry>
#else
#include <eigen3/Eigen/Geometry>
#endif
#include <unordered_map>
#include <algorithm>
#include <map>
#include <thread>
#include <queue>

#include <vtkMoveitMsgsRobotTrajectory.h>

#if SlicerROS2_LINK_MOVEIT
// MoveIt kinematics and planning includes
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/planning_scene_monitor/planning_scene_monitor.hpp>
#else
#include <moveit_msgs/msg/move_it_error_codes.hpp>
#include <moveit_msgs/srv/get_position_ik.hpp>
#endif
#include <vtkROS2ToSlicer.h>
#include <vtkSlicerToROS2.h>

#include <QTimer>
// ROS2 parameter client for reading remote node parameters
#include <rclcpp/parameter_client.hpp>
#include <chrono>

// KDL includes
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl/chainiksolverpos_nr_jl.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>

vtkStandardNewMacro(vtkMRMLROS2RobotNode);

vtkMRMLNode * vtkMRMLROS2RobotNode::CreateNodeInstance(void)
{
  return SelfType::New();
}


const char * vtkMRMLROS2RobotNode::GetNodeTagName(void)
{
  return "ROS2RobotNode";
}


vtkMRMLROS2RobotNode::vtkMRMLROS2RobotNode()
{
  mInternals = std::make_unique<vtkMRMLROS2RobotNodeInternals>();
}


vtkMRMLROS2RobotNode::~vtkMRMLROS2RobotNode()
{
  this->RemoveRobotVisualization();
}


void vtkMRMLROS2RobotNode::RemoveRobotVisualization()
{
  if (!this->GetScene()) {
    return;
  }

  // Remove nodes referenced as "model"
  int nbModelRefs = this->GetNumberOfNodeReferences("model");
  for (int i = nbModelRefs - 1; i >= 0; --i) {
    vtkMRMLNode* node = this->GetNthNodeReference("model", i);
    if (node) {
      vtkMRMLModelNode* modelNode = vtkMRMLModelNode::SafeDownCast(node);
      if (modelNode) {
        // 1. Remove the display node(s) associated with this model
        std::vector<const char*> displayNodeIDs;
        int numDisplayNodes = modelNode->GetNumberOfDisplayNodes();
        for (int d = 0; d < numDisplayNodes; ++d) {
          displayNodeIDs.push_back(modelNode->GetNthDisplayNodeID(d));
        }
        for (const char* displayNodeID : displayNodeIDs) {
          vtkMRMLNode* displayNode = this->GetScene()->GetNodeByID(displayNodeID);
          if (displayNode) {
            this->GetScene()->RemoveNode(displayNode);
          }
        }
        modelNode->RemoveAllDisplayNodeIDs();
      }
      // 2. Remove the model node itself
      this->GetScene()->RemoveNode(node);
    }
    this->RemoveNthNodeReferenceID("model", i);
  }

  // Remove nodes referenced as "lookup"
  int nbLookupRefs = this->GetNumberOfNodeReferences("lookup");
  for (int i = nbLookupRefs - 1; i >= 0; --i) {
    vtkMRMLNode* node = this->GetNthNodeReference("lookup", i);
    if (node) {
      vtkMRMLROS2Tf2LookupNode* lookupNode = vtkMRMLROS2Tf2LookupNode::SafeDownCast(node);
      if (lookupNode) {
        const char* ros2NodeID = this->GetNodeReferenceID("node");
        if (ros2NodeID) {
          lookupNode->RemoveFromROS2Node(ros2NodeID);
        }
      }
      // 2. Remove the lookup node
      this->GetScene()->RemoveNode(node);
    }
    this->RemoveNthNodeReferenceID("lookup", i);
  }

  // Clear transient visualization data, keeping the parsed URDF for rebuilding.
  mInternals->mLinkNames.clear();
  mInternals->mLinkParentNames.clear();
  mInternals->mLinkModels.clear();
  mInternals->mLookupNodes.clear();

  mNumberOfLinks = 0;
}


bool vtkMRMLROS2RobotNode::AddToROS2Node(const char * nodeId,
                                         const std::string & robotName,
                                         const std::string & parameterNodeName,
                                         const std::string & parameterName,
                                         const std::string & fixedFrame,
                                         const std::string & tfPrefix)
{
  this->SetName(mMRMLNodeName.c_str());
  std::string errorMessage;
  vtkMRMLROS2NodeNode * mrmlROSNodePtr = vtkMRMLROS2::CheckROS2NodeExists(this, nodeId, errorMessage);
  if (!mrmlROSNodePtr) {
    vtkErrorMacro(<< "AddToROS2Node: " << errorMessage);
    return false;
  }
  // Add the robot to the ros2 node
  mrmlROSNodePtr->SetNthNodeReferenceID("robot",
                                        mrmlROSNodePtr->GetNumberOfNodeReferences("robot"),
                                        this->GetID());
  this->SetNodeReferenceID("node", nodeId);
  mMRMLROS2Node = mrmlROSNodePtr;
  mInternals->mParameterNodeName = parameterNodeName;
  mInternals->mParameterName = parameterName;
  mInternals->mFixedFrame = fixedFrame;
  if ((tfPrefix == "") || ((*(tfPrefix.crend()) == '/'))) {
    mInternals->mTfPrefix = tfPrefix;
  } else {
    mInternals->mTfPrefix = tfPrefix + '/';
  }
  SetRobotDescriptionParameterNode();
  SetRobotName(robotName);
  return true;
}


bool vtkMRMLROS2RobotNode::RemoveFromROS2Node(const char * nodeId)
{
  // Check that the robot is in the scene
  std::string errorMessage;
  vtkMRMLROS2NodeNode * mrmlROSNodePtr = vtkMRMLROS2::CheckROS2NodeExists(this, nodeId, errorMessage);
  if (!mrmlROSNodePtr) {
    vtkErrorMacro(<< "RemoveFromROS2Node: " << errorMessage);
    return false;
  }

  // Remove the robot visualization
  this->RemoveRobotVisualization();

  // Remove the goal state robot if it exists
  this->RemoveGoalStateRobot();

  // Remove the parameter node
  if (mRobotDescriptionParameterNode) {
    mRobotDescriptionParameterNode->RemoveFromROS2Node(nodeId);
    this->GetScene()->RemoveNode(mRobotDescriptionParameterNode);
    mRobotDescriptionParameterNode = nullptr;
  }

  // Find and remove the reference by index in the ROS2 node
  int index = -1;
  int numRobots = mrmlROSNodePtr->GetNumberOfNodeReferences("robot");
  for (int i = 0; i < numRobots; ++i) {
    const char* refID = mrmlROSNodePtr->GetNthNodeReferenceID("robot", i);
    if (refID && std::string(refID) == this->GetID()) {
      index = i;
      break;
    }
  }

  if (index != -1) {
    mrmlROSNodePtr->RemoveNthNodeReferenceID("robot", index);
    this->SetNodeReferenceID("node", nullptr);
    mMRMLROS2Node = nullptr;
    return true;
  }

  vtkErrorMacro(<< "RemoveFromROS2Node: this robot has not been added to the ROS2 node.");
  return false;
}


bool vtkMRMLROS2RobotNode::SetRobotDescriptionParameterNode(void)
{
  // Check if the node is in the scene
  if (!this->GetScene()) {
    vtkErrorMacro(<< "SetRobotDescriptionParameterNode: robot node needs to be added to the scene first");
    return false;
  }
  // Create a new parameter node
  mRobotDescriptionParameterNode = vtkMRMLROS2ParameterNode::New();
  this->GetScene()->AddNode(mRobotDescriptionParameterNode);
  mRobotDescriptionParameterNode->SetName((mRobotName + "_parameter").c_str());
  mRobotDescriptionParameterNode->AddToROS2Node(mMRMLROS2Node->GetID(), mInternals->mParameterNodeName);
  mRobotDescriptionParameterNode->AddParameter(mInternals->mParameterName);
  ObserveParameterNode(mRobotDescriptionParameterNode);
  return true;
}


void vtkMRMLROS2RobotNode::ObserveParameterNode(vtkMRMLROS2ParameterNode * node)
{
  // Set up the observer for the robot state publisher
  if (!this->GetScene()->GetNodeByID(node->GetID())) {
    vtkErrorMacro(<< "ObserveParameterNode: robot node is not in the scene.");
    return;
  }
  node->AddObserver(vtkMRMLROS2ParameterNode::ParameterModifiedEvent, this, &vtkMRMLROS2RobotNode::ObserveParameterNodeCallback);
  this->SetAndObserveNodeReferenceID("parameter", node->GetID());
}


void vtkMRMLROS2RobotNode::ObserveParameterNodeCallback( vtkObject* caller, unsigned long, void* vtkNotUsed(callData))
{
  // Manage parameter callback when robot description is available
  vtkMRMLROS2ParameterNode* parameterNode = vtkMRMLROS2ParameterNode::SafeDownCast(caller);
  if (!parameterNode) {
    vtkErrorMacro(<< "ObserveParameterNodeCallback: parameter node is not valid");
    return;
  }
  // Use IsParameterSet to check if the parameter is set
  if (!mRobotDescriptionParameterNode->IsParameterSet(mInternals->mParameterName)) {
    // Silently return until parameter is available
    return;
  }

  if (mRobotDescriptionParameterNode->GetParameterType(mInternals->mParameterName) != "string" &&
      mRobotDescriptionParameterNode->GetParameterType(mInternals->mParameterName) != "String") {
    std::string outtype = mRobotDescriptionParameterNode->GetParameterType(mInternals->mParameterName);
    vtkErrorMacro(<< "ObserveParameterNodeCallback: parameter \"" << mInternals->mParameterName << "\" is of type " << outtype << " and not string.");
    return;
  }

  std::string newDescription = mRobotDescriptionParameterNode->GetParameterAsString(mInternals->mParameterName);
  if (newDescription != mInternals->mRobotDescription || mNumberOfLinks == 0) {
    mInternals->mRobotDescription = newDescription;
    if (ParseRobotDescription()) {
      SetupRobotVisualization();
    } else {
      vtkErrorMacro(<< "ObserveParameterNodeCallback: Failed to parse robot description");
    }
  }

}


bool vtkMRMLROS2RobotNode::RemoveGoalStateRobot()
{
  vtkMRMLScene* scene = this->GetScene();
  if (!scene) {
    vtkErrorMacro(<< "RemoveGoalStateRobot: robot node needs to be added to the scene first");
    return false;
  }

  auto removeGoalReferences = [&](const char* role) {
    int count = this->GetNumberOfNodeReferences(role);
    for (int i = count - 1; i >= 0; --i) {
      vtkMRMLNode* node = this->GetNthNodeReference(role, i);
      if (node) {
        vtkMRMLModelNode* modelNode = vtkMRMLModelNode::SafeDownCast(node);
        if (modelNode) {
          std::vector<const char*> displayNodeIDs;
          int numDisplayNodes = modelNode->GetNumberOfDisplayNodes();
          for (int d = 0; d < numDisplayNodes; ++d) {
            displayNodeIDs.push_back(modelNode->GetNthDisplayNodeID(d));
          }
          for (const char* displayNodeID : displayNodeIDs) {
            vtkMRMLNode* displayNode = scene->GetNodeByID(displayNodeID);
            if (displayNode) {
              scene->RemoveNode(displayNode);
            }
          }
          modelNode->RemoveAllDisplayNodeIDs();
        }
        scene->RemoveNode(node);
      }
      this->RemoveNthNodeReferenceID(role, i);
    }
  };

  removeGoalReferences("goal_model");
  removeGoalReferences("goal_transform");
  return true;
}


bool vtkMRMLROS2RobotNode::CreateGoalStateRobot(vtkMRMLROS2RobotNode * sourceRobot)
{
  vtkMRMLScene* scene = this->GetScene();
  if (!scene) {
    vtkErrorMacro(<< "CreateGoalStateRobot: robot node needs to be added to the scene first");
    return false;
  }

  if (!sourceRobot) {
    vtkErrorMacro(<< "CreateGoalStateRobot: source robot is null");
    return false;
  }

  if (!sourceRobot->GetScene()) {
    vtkErrorMacro(<< "CreateGoalStateRobot: source robot must be added to the scene first");
    return false;
  }

  // Check if goal robot already exists
  if (this->GetNumberOfNodeReferences("goal_model") > 0) {
    vtkWarningMacro(<< "CreateGoalStateRobot: goal robot already exists, skipping.");
    return true;
  }

  int lookupCount = sourceRobot->GetNumberOfNodeReferences("lookup");
  std::vector<vtkSmartPointer<vtkMRMLLinearTransformNode>> goalTransforms;
  goalTransforms.reserve(lookupCount);
  std::unordered_map<std::string, vtkSmartPointer<vtkMRMLLinearTransformNode>> goalTransformsByLookupId;

  for (int i = 0; i < lookupCount; ++i) {
    vtkMRMLROS2Tf2LookupNode* lookup = vtkMRMLROS2Tf2LookupNode::SafeDownCast(sourceRobot->GetNthNodeReference("lookup", i));
    if (!lookup) {
      goalTransforms.push_back(nullptr);
      continue;
    }

    vtkSmartPointer<vtkMRMLLinearTransformNode> goalTransform = vtkSmartPointer<vtkMRMLLinearTransformNode>::New();
    scene->AddNode(goalTransform);

    std::string childName = lookup->GetChildID();
    if (!mInternals->mTfPrefix.empty() && childName.rfind(mInternals->mTfPrefix, 0) == 0) {
      childName = childName.substr(mInternals->mTfPrefix.size());
    }
    std::string transformName = childName + "_goal_transform";
    goalTransform->SetName(transformName.c_str());

    vtkNew<vtkMatrix4x4> matrix;
    lookup->GetMatrixTransformToParent(matrix);
    goalTransform->SetMatrixTransformToParent(matrix);

    goalTransforms.push_back(goalTransform);
    goalTransformsByLookupId[lookup->GetID()] = goalTransform;
    this->AddNodeReferenceID("goal_transform", goalTransform->GetID());
  }

  for (int i = 0; i < lookupCount; ++i) {
    vtkMRMLROS2Tf2LookupNode* lookup = vtkMRMLROS2Tf2LookupNode::SafeDownCast(sourceRobot->GetNthNodeReference("lookup", i));
    if (!lookup || i >= static_cast<int>(goalTransforms.size()) || !goalTransforms[i]) {
      continue;
    }

    std::string parentFrame = lookup->GetParentID();
    for (int j = 0; j < lookupCount; ++j) {
      vtkMRMLROS2Tf2LookupNode* potentialParent = vtkMRMLROS2Tf2LookupNode::SafeDownCast(sourceRobot->GetNthNodeReference("lookup", j));
      if (!potentialParent || i == j || j >= static_cast<int>(goalTransforms.size()) || !goalTransforms[j]) {
        continue;
      }
      if (potentialParent->GetChildID() == parentFrame) {
        goalTransforms[i]->SetAndObserveTransformNodeID(goalTransforms[j]->GetID());
        break;
      }
    }
  }

  int modelCount = sourceRobot->GetNumberOfNodeReferences("model");
  vtkDebugMacro(<< "Found " << modelCount << " model nodes to duplicate");
  for (int i = 0; i < modelCount; ++i) {
    vtkMRMLModelNode* original = vtkMRMLModelNode::SafeDownCast(sourceRobot->GetNthNodeReference("model", i));
    if (!original) {
      continue;
    }

    auto goalTransformIt = goalTransformsByLookupId.find(original->GetTransformNodeID() ? original->GetTransformNodeID() : "");
    if (goalTransformIt == goalTransformsByLookupId.end() || !goalTransformIt->second) {
      vtkWarningMacro(<< "CreateGoalStateRobot: could not map model '"
                      << (original->GetName() ? original->GetName() : "model")
                      << "' to a goal transform");
      continue;
    }
    vtkMRMLLinearTransformNode* goalTransform = goalTransformIt->second;

    vtkSmartPointer<vtkMRMLModelNode> goal = vtkSmartPointer<vtkMRMLModelNode>::New();
    scene->AddNode(goal);

    std::string goalName = std::string(original->GetName() ? original->GetName() : "model") + "_goal";
    goal->SetName(goalName.c_str());
    vtkDebugMacro(<< "  Creating goal: " << goalName << " with transform: " << goalTransform->GetName());

    if (original->GetMesh()) {
      goal->SetAndObserveMesh(original->GetMesh());
    }

    vtkMRMLModelDisplayNode* origDisp = vtkMRMLModelDisplayNode::SafeDownCast(original->GetDisplayNode());
    vtkNew<vtkMRMLModelDisplayNode> goalDisp;
    scene->AddNode(goalDisp.GetPointer());
    if (origDisp) {
      goalDisp->Copy(origDisp);
    }
    goalDisp->SetColor(0.0, 1.0, 1.0);
    goalDisp->SetOpacity(0.30);
    goal->SetAndObserveDisplayNodeID(goalDisp->GetID());

    goal->SetAndObserveTransformNodeID(goalTransform->GetID());
    this->AddNodeReferenceID("goal_model", goal->GetID());
  }

  for (int i = 0; i < lookupCount && i < static_cast<int>(goalTransforms.size()); ++i) {
    vtkMRMLROS2Tf2LookupNode* lookup = vtkMRMLROS2Tf2LookupNode::SafeDownCast(sourceRobot->GetNthNodeReference("lookup", i));
    if (!lookup || !goalTransforms[i]) {
      continue;
    }
    vtkNew<vtkMatrix4x4> matrix;
    lookup->GetMatrixTransformToParent(matrix);
    goalTransforms[i]->SetMatrixTransformToParent(matrix);
    goalTransforms[i]->Modified();
  }

  vtkSmartPointer<vtkMRMLROS2RobotNode> sourceRobotSafe = sourceRobot;
  QTimer::singleShot(400, [this, sourceRobotSafe, goalTransforms]() {
    int lc = sourceRobotSafe->GetNumberOfNodeReferences("lookup");
    for (int i = 0; i < lc && i < static_cast<int>(goalTransforms.size()); ++i) {
      vtkMRMLROS2Tf2LookupNode* lookup = vtkMRMLROS2Tf2LookupNode::SafeDownCast(sourceRobotSafe->GetNthNodeReference("lookup", i));
      if (!lookup || !goalTransforms[i]) {
        continue;
      }
      vtkNew<vtkMatrix4x4> matrix;
      lookup->GetMatrixTransformToParent(matrix);
      goalTransforms[i]->SetMatrixTransformToParent(matrix);
      goalTransforms[i]->Modified();
    }
  });

  vtkDebugMacro(<< "goal creation complete!");
  return true;
}


bool vtkMRMLROS2RobotNode::ParseRobotDescription(void)
{
  if (!mInternals->mURDFModel) {
    try {
      mInternals->mURDFModel = std::make_shared<urdf::Model>();
    } catch (const std::exception & e) {
      vtkErrorMacro(<< "ParseRobotDescription: failed to create URDF model: " << e.what()
                    << ". Please ensure AMENT_PREFIX_PATH is properly configured.");
      return false;
    }
  }

  // Parser the urdf file into an urdf model - to get names of links and pos/ rpy
  if (!mInternals->mURDFModel->initString(mInternals->mRobotDescription)) {
    vtkErrorMacro(<< "ParseRobotDescription: failed to parse robot description");
    return false;
  }
  return true;
}


void vtkMRMLROS2RobotNode::SetupRobotVisualization(void)
{
  // Before setting up new visualization, remove any existing robot nodes 
  // to avoid duplication and leaks.
  this->RemoveRobotVisualization();

  if (!mInternals->mURDFModel) {
    vtkErrorMacro(<< "SetupRobotVisualization: URDF model not initialized");
    return;
  }

  // 1. Initialize lookup list and visual vectors from URDF
  auto root = mInternals->mURDFModel->getRoot();
  if (!root) {
    vtkErrorMacro(<< "SetupRobotVisualization: root link not found in URDF model");
    return;
  }
  
  std::string root_name = root->name;
  mInternals->mLinkNames.push_back(root_name);
  mInternals->mLinkParentNames.push_back(root_name);

  // BFS to explore links
  size_t lastExplored = 0;
  while (lastExplored < mInternals->mLinkNames.size()) {
    auto parentLink = mInternals->mURDFModel->getLink(mInternals->mLinkNames[lastExplored]);
    if (parentLink) {
      for (const auto& childLink : parentLink->child_links) {
        if (!childLink) continue;
        mInternals->mLinkNames.push_back(childLink->name);
        mInternals->mLinkParentNames.push_back(parentLink->name);
      }
    }
    lastExplored++;
  }
  mNumberOfLinks = mInternals->mLinkNames.size();

  // 2. Create MRML nodes (Lookups and Models)
  for (size_t i = 0; i < mNumberOfLinks; i++) {
    // Create Lookup
    vtkSmartPointer<vtkMRMLROS2Tf2LookupNode> lookup;
    std::string parentName = mInternals->mLinkParentNames[i];
    std::string childName = mInternals->mLinkNames[i];
    
    // For fixed frames, use the provided name, otherwise use prefix
    if (i == 0 && !mInternals->mFixedFrame.empty()) {
      lookup = mMRMLROS2Node->CreateAndAddTf2LookupNode(mInternals->mFixedFrame, mInternals->mTfPrefix + childName);
    } else {
      lookup = mMRMLROS2Node->CreateAndAddTf2LookupNode(mInternals->mTfPrefix + parentName, mInternals->mTfPrefix + childName);
    }
    mInternals->mLookupNodes.push_back(lookup);
    this->SetNthNodeReferenceID("lookup", i, lookup ? lookup->GetID() : nullptr);

    // A link can have several visuals, each with its own geometry and origin.
    std::vector< vtkSmartPointer<vtkMRMLModelNode> > linkModels;
    auto link = mInternals->mURDFModel->getLink(childName);
    auto visuals = link->visual_array;
    if (visuals.empty() && link->visual) {
      visuals.push_back(link->visual);
    }
    for (const auto& visual : visuals) {
      if (!visual || !visual->geometry) {
        continue;
      }
      std::vector< vtkSmartPointer<vtkPointSet> > meshParts;
      std::vector< std::vector<double> > meshColors;
      vtkNew<vtkTransform> geometryTf;
      // URDF geometry is in meters; Slicer geometry is in millimeters.
      geometryTf->Scale(1000.0, 1000.0, 1000.0);
      switch (visual->geometry->type) {
        case urdf::Geometry::MESH: {
          auto mesh = std::dynamic_pointer_cast<urdf::Mesh>(visual->geometry);
          std::string filename = mesh->filename;
          const std::string prefix = "package://";
          if (filename.compare(0, prefix.size(), prefix) == 0) {
            auto slash = filename.find('/', prefix.size());
            if (slash != std::string::npos) {
              auto package = filename.substr(prefix.size(), slash - prefix.size());
              try {
                filename = ament_index_cpp::get_package_share_directory(package) + filename.substr(slash);
              } catch (...) {
                vtkErrorMacro(<< "Failed to resolve package " << package);
              }
            }
          }
          LoadModelFile(filename, meshParts, meshColors);
          geometryTf->Scale(mesh->scale.x, mesh->scale.y, mesh->scale.z);
          break;
        }
        case urdf::Geometry::CYLINDER: {
          auto cylinder = std::dynamic_pointer_cast<urdf::Cylinder>(visual->geometry);
          vtkNew<vtkCylinderSource> source;
          source->SetRadius(cylinder->radius);
          source->SetHeight(cylinder->length);
          source->SetResolution(48);
          source->Update();
          meshParts.push_back(source->GetOutput());
          // VTK cylinders are along Y; URDF cylinders are along Z.
          geometryTf->RotateX(90.0);
          break;
        }
        case urdf::Geometry::BOX: {
          auto box = std::dynamic_pointer_cast<urdf::Box>(visual->geometry);
          vtkNew<vtkCubeSource> source;
          source->SetXLength(box->dim.x);
          source->SetYLength(box->dim.y);
          source->SetZLength(box->dim.z);
          source->Update();
          meshParts.push_back(source->GetOutput());
          break;
        }
        case urdf::Geometry::SPHERE: {
          auto sphere = std::dynamic_pointer_cast<urdf::Sphere>(visual->geometry);
          vtkNew<vtkSphereSource> source;
          source->SetRadius(sphere->radius);
          source->SetThetaResolution(48);
          source->SetPhiResolution(25);
          source->Update();
          meshParts.push_back(source->GetOutput());
          break;
        }
        default:
          vtkWarningMacro(<< "Unsupported visual geometry on link " << childName);
          continue;
      }

      auto material = visual->material;
      if (!material && !visual->material_name.empty()) {
        material = mInternals->mURDFModel->getMaterial(visual->material_name);
      }
      vtkNew<vtkTransform> offsetTf;
      const auto& origin = visual->origin;
      offsetTf->Translate(origin.position.x * 1000.0, origin.position.y * 1000.0, origin.position.z * 1000.0);
      double r, p, y;
      origin.rotation.getRPY(r, p, y);
      offsetTf->RotateZ(y * (180.0/vtkMath::Pi()));
      offsetTf->RotateY(p * (180.0/vtkMath::Pi()));
      offsetTf->RotateX(r * (180.0/vtkMath::Pi()));

      for (size_t partIndex = 0; partIndex < meshParts.size(); ++partIndex) {
        vtkNew<vtkTransformFilter> tf;
        tf->SetInputData(meshParts[partIndex]);
        tf->SetTransform(geometryTf);
        tf->Update();
        vtkNew<vtkMRMLModelNode> modelNode;
        this->GetScene()->AddNode(modelNode);
        modelNode->SetName((childName + "_model_" + std::to_string(linkModels.size())).c_str());
        modelNode->SetAndObserveMesh(tf->GetOutput());
        modelNode->ApplyTransform(offsetTf);

        vtkNew<vtkMRMLModelDisplayNode> displayNode;
        this->GetScene()->AddNode(displayNode);
        modelNode->SetAndObserveDisplayNodeID(displayNode->GetID());
        displayNode->SetAmbient(0.2);
        displayNode->SetDiffuse(0.8);
        if (material) {
          displayNode->SetColor(material->color.r, material->color.g, material->color.b);
          displayNode->SetOpacity(material->color.a);
        } else if (partIndex < meshColors.size() && meshColors[partIndex].size() >= 3) {
          displayNode->SetColor(meshColors[partIndex][0], meshColors[partIndex][1], meshColors[partIndex][2]);
        } else {
          displayNode->SetColor(0.5, 0.5, 0.5);
        }
        this->AddNodeReferenceID("model", modelNode->GetID());
        linkModels.push_back(modelNode);
      }
    }

    mInternals->mLinkModels.push_back(linkModels);
  }

  // 3. Finalize Transform Tree
  for (size_t i = 0; i < mInternals->mLookupNodes.size(); i++) {
    auto lookup = mInternals->mLookupNodes[i];
    if (!lookup) continue;
    lookup->SetModifiedOnLookup(i == 0);
    std::string parent = lookup->GetParentID();
    for (size_t j = 0; j < mInternals->mLookupNodes.size(); j++) {
      auto potentialParent = mInternals->mLookupNodes[j];
      if (potentialParent && potentialParent->GetChildID() == parent && i != j) {
        lookup->SetAndObserveTransformNodeID(potentialParent->GetID());
      }
    }
    if (i < mInternals->mLinkModels.size()) {
      for (auto& model : mInternals->mLinkModels[i]) {
        if (model) {
          model->SetAndObserveTransformNodeID(lookup->GetID());
        }
      }
    }
  }

  if (!SetupKDLIKWithLimits()) {
    vtkErrorMacro(<< "SetupRobotVisualization: failed to initialize KDL chain and joint limits");
  }

  // Clear transient vectors
  mInternals->mLinkModels.clear();
  mInternals->mLookupNodes.clear();
  mInternals->mLinkNames.clear();
  mInternals->mLinkParentNames.clear();
}

void vtkMRMLROS2RobotNode::LoadModelFile(const std::string& filename,
                                         std::vector< vtkSmartPointer<vtkPointSet> >& meshParts,
                                         std::vector< std::vector<double> >& meshColors)
{
  meshParts.clear();
  meshColors.clear();

  if (filename.empty()) {
    return;
  }
  
  std::string ext = vtksys::SystemTools::LowerCase(vtksys::SystemTools::GetFilenameLastExtension(filename));

  if (ext == ".stl") {
    vtkNew<vtkSTLReader> reader;
    reader->SetFileName(filename.c_str());
    reader->Update();
    meshParts.push_back(reader->GetOutput());
    meshColors.push_back({0.5, 0.5, 0.5});
    return;
  } else if (ext == ".obj") {
    vtkNew<vtkOBJReader> reader;
    reader->SetFileName(filename.c_str());
    reader->Update();
    meshParts.push_back(reader->GetOutput());
    meshColors.push_back({0.5, 0.5, 0.5});
    return;
  } else {
    std::vector<vtkAssImpMeshPart> parts = vtkAssImpConversion::vtkAssImpToPolyDataParts(filename);
    for (const auto& part : parts) {
      if (!part.PolyData) {
        continue;
      }
      meshParts.push_back(part.PolyData);
      meshColors.push_back(part.Color.empty() ? std::vector<double>{0.5, 0.5, 0.5} : part.Color);
    }
    if (!meshParts.empty()) {
      return;
    }
  }
  
  vtkErrorMacro(<< "Failed to load model file: " << filename << ". Using fallback sphere.");
  vtkNew<vtkSphereSource> sphere;
  sphere->SetRadius(10.0);
  sphere->Update();
  meshParts.push_back(sphere->GetOutput());
  meshColors.push_back({0.5, 0.5, 0.5});
}


void vtkMRMLROS2RobotNode::PrintSelf(ostream& os, vtkIndent indent)
{
  Superclass::PrintSelf(os,indent);
}


void vtkMRMLROS2RobotNode::WriteXML(ostream& of, int nIndent)
{
  Superclass::WriteXML(of, nIndent); // This will take care of referenced nodes
  vtkMRMLWriteXMLBeginMacro(of);
  vtkMRMLWriteXMLStdStringMacro(RobotName, RobotName);
  vtkMRMLWriteXMLEndMacro();
}


void vtkMRMLROS2RobotNode::ReadXMLAttributes(const char** atts)
{
  int wasModifying = this->StartModify();
  Superclass::ReadXMLAttributes(atts); // This will take care of referenced nodes
  vtkMRMLReadXMLBeginMacro(atts);
  vtkMRMLReadXMLStdStringMacro(RobotName, RobotName);
  vtkMRMLReadXMLEndMacro();
  this->EndModify(wasModifying);
}

// MoveIt IK implementation
bool vtkMRMLROS2RobotNode::SetupIKMoveIt(const std::string & groupName)
{
#if SlicerROS2_LINK_MOVEIT
  if (!mMRMLROS2Node) {
    vtkErrorMacro(<< "setupIK: ROS2 node not available");
    return false;
  }

  if (mInternals->mRobotDescription.empty()) {
    vtkErrorMacro(<< "setupIK: robot description not available");
    return false;
  }

  try {
    auto node = mMRMLROS2Node->mInternals->mNodePointer;
    std::string prefix = "robot_description_kinematics." + groupName;

    // Helper for declaring/updating parameters
    auto ensureParam = [&](const std::string& name, auto value) {
      if (!node->has_parameter(name)) {
        node->declare_parameter(name, value);
      } else {
        node->set_parameter(rclcpp::Parameter(name, value));
      }
    };

    // Set kinematics parameters
    ensureParam(prefix + ".kinematics_solver", std::string("kdl_kinematics_plugin/KDLKinematicsPlugin"));
    ensureParam(prefix + ".kinematics_solver_search_resolution", 0.005);
    ensureParam(prefix + ".kinematics_solver_timeout", 0.05);

    if (mInternals->RobotModelLoaderPtr && mInternals->PlanningSceneMonitorPtr && mInternals->IKGroupName == groupName) {
      return true; // Already configured
    }

    // Load and cache RobotModel
    mInternals->RobotModelLoaderPtr = std::make_unique<robot_model_loader::RobotModelLoader>(node, "robot_description");
    mInternals->RobotModelPtr = mInternals->RobotModelLoaderPtr->getModel();

    if (!mInternals->RobotModelPtr) {
      vtkErrorMacro(<< "setupIK: Failed to load RobotModel");
      return false;
    }

    // Cache JointModelGroup
    mInternals->JointModelGroupPtr = mInternals->RobotModelPtr->getJointModelGroup(groupName);

    if (!mInternals->JointModelGroupPtr) {
      vtkErrorMacro(<< "setupIK: joint model group '" << groupName << "' not found");
      return false;
    }

    mInternals->PlanningSceneMonitorPtr =
      std::make_shared<planning_scene_monitor::PlanningSceneMonitor>(node, "robot_description", "slicer_ros2_moveit_ik");
    if (!mInternals->PlanningSceneMonitorPtr || !mInternals->PlanningSceneMonitorPtr->getPlanningScene()) {
      vtkErrorMacro(<< "setupIK: failed to initialize PlanningSceneMonitor");
      return false;
    }
    mInternals->PlanningSceneMonitorPtr->startStateMonitor();
    mInternals->PlanningSceneMonitorPtr->startSceneMonitor();
    mInternals->PlanningSceneMonitorPtr->startWorldGeometryMonitor();
    mInternals->PlanningSceneMonitorPtr->requestPlanningSceneState();

    // Verify solver is available
    const auto& solver = mInternals->JointModelGroupPtr->getSolverInstance();

    if (!solver) {
      vtkErrorMacro(<< "setupIK: no kinematics solver for group '" << groupName << "'");
      return false;
    }

    mInternals->IKGroupName = groupName;
    return true;
  }
  catch (const std::exception& e) {
    vtkErrorMacro(<< "setupIK: exception - " << e.what());
    return false;
  }
#else
  if (!mMRMLROS2Node || !mMRMLROS2Node->mInternals || !mMRMLROS2Node->mInternals->mNodePointer) {
    vtkErrorMacro(<< "SetupIKMoveIt: ROS2 node not available");
    return false;
  }
  if (groupName.empty()) {
    vtkErrorMacro(<< "SetupIKMoveIt: groupName is empty");
    return false;
  }
  mInternals->IKGroupName = groupName;
  return true;
#endif
}

std::vector<double> vtkMRMLROS2RobotNode::ComputeMoveItIK(vtkMatrix4x4* targetPose, const std::string& tipLink, const std::vector<double>& seedJointValues, double timeout)
{
#if SlicerROS2_LINK_MOVEIT
  if (!targetPose) {
    vtkErrorMacro(<< "ComputeMoveItIK: target pose is null");
    return {};
  }

  // Setup IK if needed (only once, since we auto-discover the group)
  if (!mInternals->RobotModelPtr || !mInternals->JointModelGroupPtr) {
      vtkErrorMacro(<< "ComputeMoveItIK: SetupIKMoveIt failed");
      return {};
  }

  try {
    // Create robot state for solving
    moveit::core::RobotState robot_state(mInternals->RobotModelPtr);

    if (!seedJointValues.empty() &&
        seedJointValues.size() == mInternals->JointModelGroupPtr->getVariableCount()) {
      robot_state.setJointGroupPositions(mInternals->JointModelGroupPtr, seedJointValues);
    } else {
      robot_state.setToDefaultValues();
    }

    vtkNew<vtkMatrix4x4> targetPoseSI;
    targetPoseSI->DeepCopy(targetPose);
    vtkMRMLROS2::ToSI(targetPoseSI);

    // Convert vtkMatrix4x4 to geometry_msgs Pose
    geometry_msgs::msg::Pose pose_msg;
    pose_msg.position.x = targetPoseSI->GetElement(0, 3);  // mm to m
    pose_msg.position.y = targetPoseSI->GetElement(1, 3);
    pose_msg.position.z = targetPoseSI->GetElement(2, 3);

    // Extract rotation matrix and convert to quaternion
    Eigen::Matrix3d rot_matrix;
    for (int i = 0; i < 3; ++i) {
      for (int j = 0; j < 3; ++j) {
        rot_matrix(i, j) = targetPoseSI->GetElement(i, j);
      }
    }
    
    Eigen::Quaterniond quat(rot_matrix);
    pose_msg.orientation.x = quat.x();
    pose_msg.orientation.y = quat.y();
    pose_msg.orientation.z = quat.z();
    pose_msg.orientation.w = quat.w();

    moveit::core::GroupStateValidityCallbackFn validity_callback;
    if (mInternals->PlanningSceneMonitorPtr) {
      validity_callback =
        [this](moveit::core::RobotState* state,
               const moveit::core::JointModelGroup* joint_group,
               const double* joint_group_variable_values) -> bool {
          if (!state || !joint_group || !joint_group_variable_values) {
            return false;
          }
          planning_scene_monitor::LockedPlanningSceneRO planning_scene(mInternals->PlanningSceneMonitorPtr);
          if (!planning_scene) {
            return true;
          }

          // Check collisions against the planning scene's current robot state so
          // attached collision objects, such as runtime tools, are included.
          moveit::core::RobotState collision_state(planning_scene->getCurrentState());
          collision_state.setJointGroupPositions(joint_group, joint_group_variable_values);
          collision_state.update();

          state->setJointGroupPositions(joint_group, joint_group_variable_values);
          state->update();
          return !planning_scene->isStateColliding(collision_state, joint_group->getName());
        };
    }

    // Call IK using setFromIK and reject candidate states that collide with the current planning scene.
    bool found_ik = robot_state.setFromIK(mInternals->JointModelGroupPtr, pose_msg, tipLink, timeout, validity_callback);
    if (!found_ik) {
      // vtkWarningMacro(<< "ComputeMoveItIK: IK solution not found for group '" << mInternals->IKGroupName << "'");
      return {};
    }

    std::vector<double> solution;
    robot_state.copyJointGroupPositions(mInternals->JointModelGroupPtr, solution);
    return solution;
  }
  catch (const std::exception& e) {
    vtkErrorMacro(<< "ComputeMoveItIK: exception - " << e.what());
    return {};
  }
#else
  if (!targetPose) {
    vtkErrorMacro(<< "ComputeMoveItIK: target pose is null");
    return {};
  }
  if (!mMRMLROS2Node || !mMRMLROS2Node->mInternals || !mMRMLROS2Node->mInternals->mNodePointer) {
    vtkErrorMacro(<< "ComputeMoveItIK: ROS2 node not available");
    return {};
  }
  if (mInternals->IKGroupName.empty()) {
    vtkErrorMacro(<< "ComputeMoveItIK: call SetupIKMoveIt() first");
    return {};
  }

  auto node = mMRMLROS2Node->mInternals->mNodePointer;
  auto client = node->create_client<moveit_msgs::srv::GetPositionIK>("/compute_ik");
  const double waitSec = timeout > 0.0 ? std::max(timeout, 0.2) : 0.2;
  if (!client->wait_for_service(std::chrono::duration<double>(waitSec))) {
    return {};
  }

  auto request = std::make_shared<moveit_msgs::srv::GetPositionIK::Request>();
  request->ik_request.group_name = mInternals->IKGroupName;
  request->ik_request.ik_link_name = tipLink;
  request->ik_request.avoid_collisions = true;
  request->ik_request.pose_stamped.header.frame_id =
    !mInternals->mFixedFrame.empty() ? mInternals->mFixedFrame : mInternals->KDLRootLink;
  vtkSlicerToROS2(targetPose, request->ik_request.pose_stamped.pose, node);

  const double ikSec = timeout > 0.0 ? timeout : 0.05;
  request->ik_request.timeout.sec = static_cast<int32_t>(ikSec);
  request->ik_request.timeout.nanosec =
    static_cast<uint32_t>((ikSec - std::floor(ikSec)) * 1e9);

  const auto jointNames = this->GetJoints();
  if (!seedJointValues.empty() && seedJointValues.size() == jointNames.size()) {
    request->ik_request.robot_state.joint_state.name = jointNames;
    request->ik_request.robot_state.joint_state.position = seedJointValues;
    request->ik_request.robot_state.is_diff = false;
  } else {
    request->ik_request.robot_state.is_diff = true;
  }

  auto future = client->async_send_request(request);
  const auto deadline = std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(std::max(ikSec * 4.0, 1.0)));
  while (future.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
    rclcpp::spin_some(node);
    if (std::chrono::steady_clock::now() > deadline) {
      return {};
    }
  }

  auto response = future.get();
  if (!response || response->error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS) {
    return {};
  }

  const auto & solNames = response->solution.joint_state.name;
  const auto & solPos = response->solution.joint_state.position;
  if (jointNames.empty() || solNames.size() != solPos.size()) {
    return solPos;
  }

  std::unordered_map<std::string, double> byName;
  byName.reserve(solNames.size());
  for (size_t i = 0; i < solNames.size(); ++i) {
    byName[solNames[i]] = solPos[i];
  }
  std::vector<double> ordered;
  ordered.reserve(jointNames.size());
  for (const auto & jname : jointNames) {
    auto it = byName.find(jname);
    if (it == byName.end()) {
      return solPos;
    }
    ordered.push_back(it->second);
  }
  return ordered;
#endif
}


bool vtkMRMLROS2RobotNode::SetupKDLIKWithLimits(void)
{
  try {
    auto rootAndTip = FindRootAndTipLinks();
    if (rootAndTip.size() < 2 || rootAndTip[0].empty() || rootAndTip[1].empty()) {
      vtkErrorMacro(<< "setupKDLIKWithLimits: Failed to determine root/tip links from URDF");
      return false;
    }
    const std::string& defaultRoot = rootAndTip[0];
    const std::string& defaultTip = rootAndTip[1];
    vtkInfoMacro(<< "Auto KDL setup with limits. Root: '" << defaultRoot
                 << "' Tip: '" << defaultTip << "'");

    // Create kdltree using KDL parser
    KDL::Tree kdlTree;
    if (!kdl_parser::treeFromString(mInternals->mRobotDescription, kdlTree)) {
      vtkErrorMacro(<< "setupKDLIKWithLimits: Failed to parse URDF to KDL tree");
      return false;
    }

    // Extract chain from tree
    mInternals->KDLChain = std::make_unique<KDL::Chain>();
    if (!kdlTree.getChain(defaultRoot, defaultTip, *mInternals->KDLChain)) {
      vtkErrorMacro(<< "setupKDLIKWithLimits: Failed to extract chain from " << defaultRoot << " to " << defaultTip);
      return false;
    }else{
      vtkInfoMacro(<< "setupKDLIKWithLimits: Successfully extracted chain from " << defaultRoot << " to " << defaultTip);
    }

    // Get number of joints in KDL chain
    unsigned int nj = mInternals->KDLChain->getNrOfJoints();

    // Initialize joint limits arrays
    mInternals->KDLJointMin = KDL::JntArray(nj);
    mInternals->KDLJointMax = KDL::JntArray(nj);

    // Extract joint limits from mURDFModel
    unsigned int joint_idx = 0;
    for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
      const KDL::Segment& segment = mInternals->KDLChain->getSegment(i);
      const KDL::Joint& joint = segment.getJoint();
      
      if (joint.getType() != KDL::Joint::None) {
        std::string joint_name = joint.getName();
        // Print joint name for debugging
        vtkInfoMacro(<< "Processing joint: " << joint_name);
        auto urdf_joint = mInternals->mURDFModel ? mInternals->mURDFModel->getJoint(joint_name) : nullptr;
          
          // Check if joint is continuous
          if (urdf_joint && urdf_joint->type == urdf::Joint::CONTINUOUS) {
              mInternals->KDLJointMin(joint_idx) = -2 * vtkMath::Pi(); 
              mInternals->KDLJointMax(joint_idx) = 2 * vtkMath::Pi();
              vtkInfoMacro(<< "  Joint " << joint_name << " is CONTINUOUS. Setting wide limits [-2pi, 2pi].");
          } 
          else if (urdf_joint && urdf_joint->limits) {
            // Otherwise, get limits if available
            mInternals->KDLJointMin(joint_idx) = urdf_joint->limits->lower;
            mInternals->KDLJointMax(joint_idx) = urdf_joint->limits->upper;
          } 
          else {
            // Default limits if not specified
            mInternals->KDLJointMin(joint_idx) = -vtkMath::Pi();
            mInternals->KDLJointMax(joint_idx) = vtkMath::Pi();
          }
          joint_idx++;
        }
      }

    // Create solvers (NR_JL with joint limits)
    mInternals->KDLFkSolver = std::make_unique<KDL::ChainFkSolverPos_recursive>(*mInternals->KDLChain);
    mInternals->KDLIkSolverVel = std::make_unique<KDL::ChainIkSolverVel_pinv>(*mInternals->KDLChain);
    mInternals->KDLIkSolverJL = std::make_unique<KDL::ChainIkSolverPos_NR_JL>(
        *mInternals->KDLChain, mInternals->KDLJointMin, mInternals->KDLJointMax, *mInternals->KDLFkSolver, *mInternals->KDLIkSolverVel, 100, 1e-6);

    mInternals->KDLRootLink = defaultRoot;
    mInternals->KDLTipLink = defaultTip;
    mInternals->KDLUseJointLimits = true;

    // Print joint limits for verification
    vtkInfoMacro(<< "Joint limits for KDL IK solver:");
    for (unsigned int j = 0; j < nj; j++) {
      vtkInfoMacro(<< "  Joint " << j << ": [" << mInternals->KDLJointMin(j) << ", " << mInternals->KDLJointMax(j) << "]");
    }

    vtkInfoMacro(<< "setupKDLIKWithLimits: Successfully initialized KDL IK solver (NR_JL) for chain " 
                 << defaultRoot << " -> " << defaultTip 
                 << " with " << mInternals->KDLChain->getNrOfJoints() << " joints and joint limits");
 
    return true;
  }
  catch (const std::exception& e) {
    vtkErrorMacro(<< "setupKDLIKWithLimits: exception - " << e.what());
    return false;
  }
}

std::vector<std::string> vtkMRMLROS2RobotNode::FindRootAndTipLinks() const
{
  if (!mInternals->mURDFModel) {
    vtkErrorMacro(<< "FindRootAndTipLinks: URDF model is null");
    return {};
  }
  auto urdfRoot = mInternals->mURDFModel->getRoot();
  if (!urdfRoot) {
    vtkErrorMacro(<< "FindRootAndTipLinks: URDF root link is null");
    return {};
  }

  // Auto-detect structural root: first child of URDF root with no inertia AND has children
  // This finds the kinematic root (e.g., "base_link") rather than the physical tree root
  auto rootLink = urdfRoot;
  for (const auto& childLink : urdfRoot->child_links) {
    if (childLink && !childLink->inertial && !childLink->child_links.empty()) {
      rootLink = childLink;
      break;
    }
  }

  std::string rootLinkName = rootLink->name;
  std::string tipLinkName = rootLinkName;

  struct TraversalState
  {
    std::shared_ptr<const urdf::Link> Link;
    int MovableJointCount;
    int Depth;
  };

  int bestMovableJointCount = -1;
  int bestDepth = -1;

  std::queue<TraversalState> bfsQueue;
  bfsQueue.push({rootLink, 0, 0});

  while (!bfsQueue.empty()) {
    auto state = bfsQueue.front();
    bfsQueue.pop();

    if (!state.Link) {
      continue;
    }

    if (state.Link->child_links.empty()) {
      if (state.MovableJointCount > bestMovableJointCount ||
          (state.MovableJointCount == bestMovableJointCount && state.Depth > bestDepth)) {
        bestMovableJointCount = state.MovableJointCount;
        bestDepth = state.Depth;
        tipLinkName = state.Link->name;
      }
      continue;
    }

    for (const auto& childLink : state.Link->child_links) {
      int movableJointCount = state.MovableJointCount;
      if (childLink && childLink->parent_joint && childLink->parent_joint->type != urdf::Joint::FIXED) {
        movableJointCount++;
      }
      bfsQueue.push({childLink, movableJointCount, state.Depth + 1});
    }
  }

  return {rootLinkName, tipLinkName};
}


std::vector<double> vtkMRMLROS2RobotNode::ComputeKDLIK(vtkMatrix4x4* targetPose,
                                                       const std::vector<double>& seedJointValues)
{
  if (!targetPose) {
    vtkErrorMacro(<< "ComputeKDLIK: target pose is null");
    return {};
  }

  if (!mInternals->KDLUseJointLimits && !mInternals->KDLIkSolver) {
    vtkErrorMacro(<< "ComputeKDLIK: KDL IK solver not initialized. Call setupKDLIK or setupKDLIKWithLimits first");
    return {};
  }

  if (mInternals->KDLUseJointLimits && !mInternals->KDLIkSolverJL) {
    vtkErrorMacro(<< "ComputeKDLIK: KDL IK solver with joint limits not initialized. Call setupKDLIKWithLimits first");
    return {};
  }

  try {
    // Convert vtkMatrix4x4 to KDL Frame
    vtkNew<vtkMatrix4x4> targetPoseSI;
    targetPoseSI->DeepCopy(targetPose);
    vtkMRMLROS2::ToSI(targetPoseSI);

    KDL::Frame targetFrame;
    
    // Set position (convert mm to m)
    targetFrame.p.x(targetPoseSI->GetElement(0, 3));
    targetFrame.p.y(targetPoseSI->GetElement(1, 3));
    targetFrame.p.z(targetPoseSI->GetElement(2, 3));
    
    // Set rotation
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        targetFrame.M(i, j) = targetPoseSI->GetElement(i, j);
      }
    }

    // Setup seed configuration
    KDL::JntArray qSeed(mInternals->KDLChain->getNrOfJoints());
    if (!seedJointValues.empty() && seedJointValues.size() == mInternals->KDLChain->getNrOfJoints()) {
      for (size_t i = 0; i < seedJointValues.size(); i++) {
        qSeed(i) = seedJointValues[i];
        // vtkInfoMacro(<< "Seed joint " << i << ": " << qSeed(i));
      }
    } else {
      // Use zeros as default seed
      vtkInfoMacro(<< "ComputeKDLIK: Using zero joint angles as seed");
      qSeed.data.setZero();
    }

    // Solve IK
    KDL::JntArray qSolution(mInternals->KDLChain->getNrOfJoints());
    int result;
    
    if (mInternals->KDLUseJointLimits) {
      result = mInternals->KDLIkSolverJL->CartToJnt(qSeed, targetFrame, qSolution);
    } else {
      result = mInternals->KDLIkSolver->CartToJnt(qSeed, targetFrame, qSolution);
    }

    if (result < 0) {
      // vtkWarningMacro(<< "ComputeKDLIK: IK solution not found (error code: " << result << ")");
      return {};
    }

    std::vector<double> solution;
    solution.reserve(qSolution.rows());
    for (unsigned int i = 0; i < qSolution.rows(); i++) {
      solution.push_back(qSolution(i));
    }
    return solution;
  }
  catch (const std::exception& e) {
    vtkErrorMacro(<< "ComputeKDLIK: exception - " << e.what());
    return {};
  }
}


std::vector<std::string> vtkMRMLROS2RobotNode::GetSegments()
{
  std::vector<std::string> segmentNames;
  if (!mInternals->KDLChain) {
    vtkWarningMacro(<< "GetSegments: KDL chain not initialized");
    return segmentNames;
  }
  for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
    const KDL::Segment& segment = mInternals->KDLChain->getSegment(i);
    segmentNames.push_back(segment.getName());
  }
  return segmentNames;
}

std::vector<std::string> vtkMRMLROS2RobotNode::GetJoints()
{
  std::vector<std::string> jointNames;
  if (!mInternals->KDLChain) {
    vtkWarningMacro(<< "GetJoints: KDL chain not initialized");
    return jointNames;
  }
  for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
    const KDL::Segment& segment = mInternals->KDLChain->getSegment(i);
    const KDL::Joint& joint = segment.getJoint();
    if (joint.getType() != KDL::Joint::None) {
      jointNames.push_back(joint.getName());
    }
  }
  return jointNames;
}

std::vector<double> vtkMRMLROS2RobotNode::GetJointLowerPositionLimits()
{
  std::vector<double> lower;
  if (!mInternals->KDLChain) {
    vtkWarningMacro(<< "GetJointLowerPositionLimits: KDL chain not initialized");
    return lower;
  }
  int joint_idx = 0;
  for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
    const KDL::Joint& joint = mInternals->KDLChain->getSegment(i).getJoint();
    if (joint.getType() != KDL::Joint::None) {
      lower.push_back(mInternals->KDLJointMin(joint_idx));
      joint_idx++;
    }
  }
  return lower;
}

std::vector<double> vtkMRMLROS2RobotNode::GetJointUpperPositionLimits()
{
  std::vector<double> upper;
  if (!mInternals->KDLChain) {
    vtkWarningMacro(<< "GetJointUpperPositionLimits: KDL chain not initialized");
    return upper;
  }
  int joint_idx = 0;
  for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
    const KDL::Joint& joint = mInternals->KDLChain->getSegment(i).getJoint();
    if (joint.getType() != KDL::Joint::None) {
      upper.push_back(mInternals->KDLJointMax(joint_idx));
      joint_idx++;
    }
  }
  return upper;
}

std::vector<double> vtkMRMLROS2RobotNode::GetJointVelocityLimits()
{
  std::vector<double> vel;
  if (!mInternals->KDLChain) {
    vtkWarningMacro(<< "GetJointVelocityLimits: KDL chain not initialized");
    return vel;
  }
  for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
    const KDL::Joint& joint = mInternals->KDLChain->getSegment(i).getJoint();
    if (joint.getType() != KDL::Joint::None) {
      auto urdf_joint = mInternals->mURDFModel ? mInternals->mURDFModel->getJoint(joint.getName()) : nullptr;
      double v = 0.0;
      if (urdf_joint && urdf_joint->limits) {
        v = urdf_joint->limits->velocity;
      }
      vel.push_back(v);
    }
  }
  return vel;
}

std::vector<std::string> vtkMRMLROS2RobotNode::GetJointTypes()
{
  std::vector<std::string> types;
  if (!mInternals->KDLChain) {
    vtkWarningMacro(<< "GetJointTypes: KDL chain not initialized");
    return types;
  }
  for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
    const KDL::Joint& joint = mInternals->KDLChain->getSegment(i).getJoint();
    if (joint.getType() == KDL::Joint::None) continue;
    auto urdf_joint = mInternals->mURDFModel ? mInternals->mURDFModel->getJoint(joint.getName()) : nullptr;
    std::string type_str = "revolute";
    if (urdf_joint) {
      switch (urdf_joint->type) {
        case urdf::Joint::PRISMATIC:   type_str = "prismatic";  break;
        case urdf::Joint::CONTINUOUS:  type_str = "continuous"; break;
        case urdf::Joint::REVOLUTE:    type_str = "revolute";   break;
        default:                       type_str = "revolute";   break;
      }
    }
    types.push_back(type_str);
  }
  return types;
}

vtkMatrix4x4* vtkMRMLROS2RobotNode::ComputeLocalTransform(const std::vector<double>& jointValues, vtkMatrix4x4* outTransform, const std::string& linkName)
{
  if (!outTransform || !mInternals->KDLChain) return nullptr;

  // 1. Find the Segment and its Joint Index
  size_t segmentIndex = 0;
  bool found = false;
  size_t kdlJointIndex = 0; // Tracks which "q" index corresponds to this segment

  for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
    const KDL::Segment& seg = mInternals->KDLChain->getSegment(i);
    
    // Count moving joints up to this point to find the correct 'q' index
    if (seg.getJoint().getType() != KDL::Joint::None) {
        if (seg.getName() == linkName) {
            segmentIndex = i;
            found = true;
            break;
        }
        kdlJointIndex++;
    } else if (seg.getName() == linkName) {
        // Found it, but it's a fixed joint (no q index increment)
        segmentIndex = i;
        found = true;
        break;
    }
  }

  if (!found) {
     vtkErrorMacro(<< "Link '" << linkName << "' not found.");
     return nullptr;
  }

  // 2. Get the specific joint angle for this segment
  double q_val = 0.0;
  const KDL::Segment& targetSeg = mInternals->KDLChain->getSegment(segmentIndex);
  
  if (targetSeg.getJoint().getType() != KDL::Joint::None) {
      if (kdlJointIndex < jointValues.size()) {
          q_val = jointValues[kdlJointIndex];
      } else {
          vtkErrorMacro(<< "Joint index out of bounds.");
          return nullptr;
      }
  }

  // 3. Compute LOCAL Pose (Parent -> Child)
  // This is what Slicer needs for nested hierarchies.
  KDL::Frame localFrame = targetSeg.pose(q_val);

  // 4. Convert to VTK Matrix
  outTransform->Identity();
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      outTransform->SetElement(r, c, localFrame.M(r, c));
    }
    // Set translation (meters)
    outTransform->SetElement(r, 3, localFrame.p(r));
  }
  // Scale Meters -> Millimeters
  vtkMRMLROS2::FromSI(outTransform);

  return outTransform;
}

vtkMatrix4x4* vtkMRMLROS2RobotNode::ComputeKDLFK(const std::vector<double>& jointValues, vtkMatrix4x4* outTransform, const std::string& linkName)
{
  if (!outTransform) {
    vtkErrorMacro(<< "ComputeKDLFK: output transform is null");
    return nullptr;
  }
  if (!mInternals->KDLChain || !mInternals->KDLFkSolver) {
    vtkWarningMacro(<< "ComputeKDLFK: KDL chain or FK solver not initialized");
    return nullptr;
  }
  if (jointValues.size() != mInternals->KDLChain->getNrOfJoints()) {
    vtkErrorMacro(<< "ComputeKDLFK: expected " << mInternals->KDLChain->getNrOfJoints()
                  << " joint values but got " << jointValues.size());
    return nullptr;
  }

  unsigned int segmentIndex = mInternals->KDLChain->getNrOfSegments() - 1; 

  if (!linkName.empty()) {
    bool found = false;
    for (unsigned int i = 0; i < mInternals->KDLChain->getNrOfSegments(); i++) {
      if (mInternals->KDLChain->getSegment(i).getName() == linkName) {
        segmentIndex = i;
        found = true;
        break;
      }
    }
    if (!found) {
      vtkErrorMacro(<< "ComputeKDLFK: link '" << linkName << "' not found in KDL chain");
      return nullptr;
    }
  }

  KDL::JntArray q(mInternals->KDLChain->getNrOfJoints());
  for (unsigned int i = 0; i < q.rows(); i++) {
    q(i) = jointValues[i];
  }


  KDL::Frame frame;
  // KDL uses 1-based indexing for 'segmentNr', so we add 1 to our 0-based index.
  int result = mInternals->KDLFkSolver->JntToCart(q, frame, segmentIndex + 1);
  
  if (result < 0) {
    vtkErrorMacro(<< "ComputeKDLFK: KDL FK failed with error code " << result);
    return nullptr;
  }

  

  outTransform->Identity();

  // Copy Rotation
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) {
      outTransform->SetElement(r, c, frame.M(r, c));
    }
  }

  // Copy Translation (Applying scale)
  outTransform->SetElement(0, 3, frame.p.x());
  outTransform->SetElement(1, 3, frame.p.y());
  outTransform->SetElement(2, 3, frame.p.z());
  vtkMRMLROS2::FromSI(outTransform);

  return outTransform;
}


void vtkMRMLROS2RobotNode::UpdateScene(vtkMRMLScene *scene)
{
  Superclass::UpdateScene(scene);
  int nbNodeRefs = this->GetNumberOfNodeReferences("node");
  if (nbNodeRefs == 0) {
    // assigned to the default ROS node
    auto defaultNode = scene->GetFirstNodeByName("ros2:node:slicer");
    auto nodeId = defaultNode->GetID();
    if(!defaultNode) {
      vtkErrorMacro(<< "UpdateScene: default ros2 node unavailable. Unable to set reference for broadcaster \"" << GetName() << "\"");
      return;
    }
    defaultNode->SetNthNodeReferenceID("robot", defaultNode->GetNumberOfNodeReferences("robot"),this->GetID());
    this->SetNodeReferenceID("node", nodeId);
  } else if (nbNodeRefs == 1) {
    auto defaultNode = scene->GetFirstNodeByName("ros2:node:slicer");
    auto nodeId = defaultNode->GetID();
    defaultNode->SetNthNodeReferenceID("robot", defaultNode->GetNumberOfNodeReferences("robot"), this->GetID());
    this->SetNodeReferenceID("node", nodeId);
  } else {
    vtkErrorMacro(<< "UpdateScene: more than one ROS2 node reference defined for broadcaster \"" << GetName() << "\"");
  }
}
