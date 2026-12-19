#pragma once
#include <sstream>

// A line-oriented adapter for the local, hardware-free web demo.
void interactive() {
  startDemo();
  string line;
  while (getline(cin,line)) {
    istringstream input(line);
    int elapsed;
    string method,path,key,body;
    if (!(input>>elapsed>>method>>path>>key)) return;
    advance(clamp(elapsed,0,180000));
    if (method=="GET" && path=="/api/status") {
      cout<<"200 "<<snapshot<<endl;
      continue;
    }
    JsonDocument response;
    int code=200;
    if (method=="GET" && path.find("/api/command?id=")==0) {
      const uint32_t id=strtoul(path.c_str()+16,nullptr,10);
      if (id && commandResults[id%RESULT_SLOTS].id==id) response=result(id);
      else { code=404; response["error"]="unknown_command"; }
    } else if (method=="POST" && path.find("/api/")==0 && path!="/api/cam/heartbeat") {
      getline(input>>ws,body);
      JsonDocument args;
      if (deserializeJson(args,body) || !args.is<JsonObject>()) {
        code=400; response["error"]="invalid_json";
      } else {
        uint32_t id=0;
        bool conflict=false;
        const bool stop=path=="/api/estop" && args["active"]==true;
        const bool off=path==ACT && args["pump_pct"]==0 && args.size()==1;
        if (enqueue(path.c_str(),body.c_str(),stop,off,id,key=="-"?"":key.c_str(),&conflict)) {
          tickControl();
          code=202; response["command_id"]=id; response["queued"]=true; response["boot_id"]=camBootId;
        } else {
          code=conflict?409:503;
          response["error"]=conflict?"idempotency_conflict":"queue_or_control_unavailable";
        }
      }
    } else { code=404; response["error"]="unknown_endpoint"; }
    string json; serializeJson(response,json);
    cout<<code<<" "<<json<<endl;
  }
}
