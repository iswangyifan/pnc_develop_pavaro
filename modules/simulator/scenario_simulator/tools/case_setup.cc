#include <google/protobuf/text_format.h>
#include <google/protobuf/util/json_util.h>
#include <google/protobuf/struct.pb.h>
#include <cmath>
#include <fstream>
#include <iostream>
#include <iterator>
#include <set>
#include <stdexcept>
#include "sim_scenario.pb.h"
#include "virtual_scene.pb.h"
#include "truck_config.pb.h"
using deepway::simulator::ScenarioConfig;
using deepway::pnc::TruckConfig;
std::string Read(const std::string& path) {
  std::ifstream file(path); if (!file) throw std::runtime_error("cannot read " + path);
  return std::string(std::istreambuf_iterator<char>(file), {});
}
void Write(const std::string& path, const std::string& text) {
  std::ofstream file(path);file << text;file.close();if(!file)throw std::runtime_error("cannot write " + path);
}
std::string Json(const google::protobuf::Message& message) {
  std::string json;google::protobuf::util::JsonPrintOptions options;options.preserve_proto_field_names=true;
  if(!google::protobuf::util::MessageToJsonString(message,&json,options).ok())throw std::runtime_error("JSON serialization failed");
  return json;
}
std::string Text(const google::protobuf::Message& message) {
  std::string text;if(!google::protobuf::TextFormat::PrintToString(message,&text))throw std::runtime_error("text serialization failed");return text;
}
bool Finite(const google::protobuf::Message& msg) {
  const auto* r=msg.GetReflection();std::vector<const google::protobuf::FieldDescriptor*> fields;r->ListFields(msg,&fields);
  for(const auto* f:fields)for(int i=0,n=f->is_repeated()?r->FieldSize(msg,f):1;i<n;++i){
    if(f->cpp_type()==google::protobuf::FieldDescriptor::CPPTYPE_DOUBLE&&!std::isfinite(f->is_repeated()?r->GetRepeatedDouble(msg,f,i):r->GetDouble(msg,f)))return false;
    if(f->cpp_type()==google::protobuf::FieldDescriptor::CPPTYPE_MESSAGE&&!Finite(f->is_repeated()?r->GetRepeatedMessage(msg,f,i):r->GetMessage(msg,f)))return false;
  }return true;
}
int main(int argc,char**argv) {
  try {
    const bool describe=argc==4&&std::string(argv[1])=="--describe";
    if(!describe&&argc!=7)throw std::runtime_error("expected base truck overrides library output selected_id");
    ScenarioConfig config;TruckConfig truck;
    if(!google::protobuf::TextFormat::ParseFromString(Read(argv[describe?2:1]),&config)||!google::protobuf::TextFormat::ParseFromString(Read(argv[describe?3:2]),&truck))throw std::runtime_error("invalid baseline protobuf");
    if(describe){std::cout<<"{\"scenario\":"<<Json(config)<<",\"truck\":"<<Json(truck)<<"}";return 0;}
    google::protobuf::Struct request;
    if(!google::protobuf::util::JsonStringToMessage(Read(argv[3]),&request).ok())throw std::runtime_error("invalid overrides JSON");
    ScenarioConfig patch;
    const auto& values=request.fields();
    const auto entry=values.find("scenario");
    if(entry==values.end()||!google::protobuf::util::JsonStringToMessage(Json(entry->second.struct_value()),&patch).ok())throw std::runtime_error("invalid scenario overrides");
    config.MergeFrom(patch);
    // 路面按用例生成；交通实体全部来自当前场景库/显式领航，排除模板残留。
    config.clear_obstacle();config.mutable_traffic_flow()->set_enable(false);
    config.mutable_lane_source()->clear_segment();
    const std::string road=values.at("road").string_value();
    if(road=="straight"){
      auto* segment=config.mutable_lane_source()->add_segment();segment->set_length(values.at("road_length_m").number_value());segment->set_curvature(0);
    } else if(road=="curve"||road=="s_curve"){
      if(patch.lane_source().segment_size()==0)throw std::runtime_error("curve road requires at least one segment");
      for(const auto& seg:patch.lane_source().segment()){
        if(!std::isfinite(seg.length())||seg.length()<=0||!std::isfinite(seg.curvature()))throw std::runtime_error("invalid road segment");
        *config.mutable_lane_source()->add_segment()=seg;
      }
    } else if(road=="osm"||road=="ramp"){
      if(config.lane_source().osm_file().empty())throw std::runtime_error("osm road requires osm_file");
    } else if(road!="oval"){
      throw std::runtime_error("unsupported road");
    }
    const double mass=values.at("mass_ton").number_value();
    if(!Finite(config)||!std::isfinite(mass)||mass<=0)throw std::runtime_error("non-finite configuration");
    truck.set_default_mass(mass);config.mutable_platoon()->set_vehicle_weight_ton(mass);
    deepway::safety_guardian::VirtualSceneLibrary library;
    if(!google::protobuf::TextFormat::ParseFromString(Read(argv[4]),&library)||!Finite(library))throw std::runtime_error("invalid scene library");
    std::set<int> cases,objects;bool found=false;
    for(const auto& scene:library.scenario()){
      if(scene.id()<=0||!cases.insert(scene.id()).second)throw std::runtime_error("duplicate/invalid scene id");
      if(scene.id()!=std::stoi(argv[6]))continue;
      found=true;
      for(const auto& object:scene.object()){
        if(object.id()<0||object.id()>2146483647||(object.id()>0&&!objects.insert(object.id()).second)||object.shape().kind()!=deepway::safety_guardian::VirtualSceneShape::PREDICTION)throw std::runtime_error("invalid object id or unsupported OCC");
        if(object.shape().length()<=0||object.shape().width()<=0||object.shape().height()<=0)throw std::runtime_error("invalid physical dimensions");
      }
    }
    if(!found)throw std::runtime_error("selected scene not found");
    const std::string out=argv[5];
    Write(out+"/conf/pnc/simulator/current_scenario.pb.txt",Text(config));
    Write(out+"/conf/pnc/common/truck_config.pb.txt",Text(truck));
    Write(out+"/conf/pnc/simulator/virtual_scene_library.pb.txt",Text(library));
    Write(out+"/effective-config.json","{\"scenario\":"+Json(config)+",\"truck\":"+Json(truck)+",\"initialization\":\"cold_start\"}");
    return 0;
  } catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}
}
