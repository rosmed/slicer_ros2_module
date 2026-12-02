#include <vtkMRMLROS2Utils.h>

#include <vtkMRMLScene.h>
#include <vtkMRMLROS2NodeNode.h>

#include <rclcpp/rclcpp.hpp>

#include <signal.h>
#include <filesystem>
#if defined(_WIN32)
#include <windows.h>
#else
#include <dlfcn.h>
#endif


namespace {
std::string DetectRelocatableAmentPrefix(void)
{
  std::string libPath;
#if defined(_WIN32)
  HMODULE hModule = nullptr;
  if (GetModuleHandleExA(
        GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
        reinterpret_cast<LPCSTR>(&DetectRelocatableAmentPrefix),
        &hModule)) {
    char buf[MAX_PATH];
    DWORD len = GetModuleFileNameA(hModule, buf, MAX_PATH);
    if (len > 0 && len < MAX_PATH) {
      libPath.assign(buf, len);
    }
  }
#else
  Dl_info info;
  if (dladdr(reinterpret_cast<const void*>(&DetectRelocatableAmentPrefix), &info) && info.dli_fname) {
    libPath = info.dli_fname;
  }
#endif
  if (libPath.empty()) {
    return std::string();
  }
  std::error_code ec;
  std::filesystem::path dir = std::filesystem::path(libPath).parent_path();
  // Walk up a few levels looking for <prefix>/share/ament_index (e.g. from
  // <ext>/lib/Slicer-X.Y/qt-loadable-modules/libvtkSlicerROS2ModuleMRML.*)
  for (int i = 0; i < 5 && !dir.empty(); ++i) {
    if (std::filesystem::is_directory(dir / "share" / "ament_index", ec)) {
      return dir.string();
    }
    std::filesystem::path parent = dir.parent_path();
    if (parent == dir) {
      break;
    }
    dir = parent;
  }
  return std::string();
}
} // namespace


void vtkMRMLROS2SignalHandler(int)
{
  vtkMRMLROS2::ROSShutdown();
  abort();
}


bool vtkMRMLROS2::ROSInit(void)
{
  if (rclcpp::ok()) {
    return true;
  }

  const char * amentPrefix = std::getenv("AMENT_PREFIX_PATH");
  if (!amentPrefix || strlen(amentPrefix) == 0) {
    std::string detectedPrefix = DetectRelocatableAmentPrefix();
#ifdef ROS2_INSTALL_PREFIX
    if (detectedPrefix.empty()) {
      std::error_code ec;
      if (std::filesystem::is_directory(ROS2_INSTALL_PREFIX, ec)) {
        detectedPrefix = ROS2_INSTALL_PREFIX;
      }
    }
#endif
    if (!detectedPrefix.empty()) {
#ifdef _WIN32
      _putenv_s("AMENT_PREFIX_PATH", detectedPrefix.c_str());
#else
      setenv("AMENT_PREFIX_PATH", detectedPrefix.c_str(), 1);
#endif
    }
  }

  try {
#if defined(__APPLE__)
    // Pre-load the logging implementation via @rpath so that subsequent
    // bare-name dlopen("librcl_logging_spdlog.dylib") finds it in memory.
    dlopen("@rpath/librcl_logging_spdlog.dylib", RTLD_NOW | RTLD_GLOBAL);
#endif

    const char * fake_argv[] = {"SlicerROS", nullptr};
    int argc = 1;
    rclcpp::init(argc, fake_argv);
    // remove ROS signal handlers since they won't abort
    rclcpp::uninstall_signal_handlers();
    // use our own to make sure ROS closes properly
    signal(SIGINT, vtkMRMLROS2SignalHandler);
  } catch (const std::exception & e) {
    vtkGenericWarningMacro(<< "vtkMRMLROS2::ROSInit failed: " << e.what());
    return false;
  } catch (...) {
    vtkGenericWarningMacro(<< "vtkMRMLROS2::ROSInit failed with an unknown exception.");
    return false;
  }
  return true;
}


void vtkMRMLROS2::ROSShutdown(void)
{
  rclcpp::shutdown();
}


vtkMRMLROS2NodeNode * vtkMRMLROS2::CheckROS2NodeExists(vtkMRMLNode * nodeInScene, const char * nodeId, std::string & errorMessage)
{
  vtkMRMLScene * scene = nodeInScene->GetScene();
  if (!scene) {
    errorMessage = std::string("node \"") + nodeInScene->GetName() + "\" needs to be added to the scene first";
    return nullptr;
  }
  vtkMRMLNode * rosNodeBasePtr = scene->GetNodeByID(nodeId);
  if (!rosNodeBasePtr) {
    errorMessage = "unable to locate node";
    return nullptr;
  }
  vtkMRMLROS2NodeNode * rosNodePtr = dynamic_cast<vtkMRMLROS2NodeNode *>(rosNodeBasePtr);
  if (!rosNodePtr) {
    errorMessage = std::string(rosNodeBasePtr->GetName()) + " doesn't seem to be a vtkMRMLROS2NodeNode";
    return nullptr;
  }
  return rosNodePtr;
}
