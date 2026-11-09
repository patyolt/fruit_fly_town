#pragma once
#include "fft/model/Scene.hpp"
#include <nlohmann/json.hpp>
namespace fft { Scene loadScene(const std::string&); Scene parseScene(const nlohmann::json&); nlohmann::json snapshot(const Scene&,int); void simulateToFile(const std::string&,const std::string&,const std::string& module="all"); }
