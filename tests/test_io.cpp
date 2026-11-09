#include "check.hpp"
#include "fft/io/SceneIO.hpp"
#include "fft/model/Simulation.hpp"
int main() {
 using nlohmann::json;
 json j={{"schema_version",1},{"bodies",json::array({{{"id","a"},{"position",{0,0,2}}}})}};
 auto scene=fft::parseScene(j); require(scene.bodies.size()==1,"Scene lost body");
 auto state=fft::snapshot(scene,1); require(state["bodies"][0]["id"]=="a","Cache lost stable ID");
 j["settings"]={{"timestep",0}}; bool invalid=false;
 try { fft::parseScene(j); } catch(...) { invalid=true; } require(invalid,"Zero timestep accepted");
 j.erase("settings"); j["bodies"][0]["material"]="missing"; bool unknown=false;
 try { fft::parseScene(j); } catch(...) { unknown=true; } require(unknown,"Unknown material reference accepted");
 j["physical_materials"]={{"missing",{{"type","RIGID"},{"density",700}}}};
 require(fft::parseScene(j).materials.size()==1,"Typed material registry lost entry");
 bool unsupported=false; try { fft::Simulation sim(scene,"fluid"); } catch(...) { unsupported=true; }
 require(unsupported,"Unimplemented PBF must not silently produce fake physics");
}
