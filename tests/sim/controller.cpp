// Host regression tests exercise the same command queue, status and control tick as the ESP32.
#include "board.h"

constexpr auto MOVE="/api/motion/move", CAL="/api/motion/calibrate", SESSION="/api/motion/calibration_session";
constexpr auto CLIMATE_PATH="/api/climate/config", ORIGIN="/api/motion/set_origin", ENABLE="/api/motion/enable";
constexpr auto ACT="/api/actuators", TEST="/api/test/run", STEP_PATH="/api/motion/step";
constexpr auto BEGIN=R"({"confirmed":true})";
constexpr auto RAISE=R"({"rain_rh":75})";

void boot() {
  loadConfig(); initActuators(); initMotion();
  controlTaskHandle=&nowMs;
  configWrites=1; configResults=2; camBootId=123;
  humidityBootAt=nowMs;
  tickControl();
}
void advance(int ms,bool sensors=true) {
  while (ms>0) {
    const auto step=min(ms,10);
    nowMs+=step; ms-=step;
    if (sensors) for (auto &r:readings) if (r.ok) r.good=nowMs;
    for (auto a:axis) a->advance(step);
    persistConfig();
    tickControl();
  }
}
void finishMove() {
  for (auto a:axis) a->here=a->goal;
  tickControl();
}
uint32_t submit(const char* path,const char* body="{}",const char* key="") {
  uint32_t id=0;
  JsonDocument args;
  assert(!deserializeJson(args,body));
  const bool stop=!strcmp(path,"/api/estop") && args["active"]==true;
  const bool off=!strcmp(path,ACT) && args["pump_pct"].is<float>() && args["pump_pct"]==0 && args.size()==1;
  assert(enqueue(path,body,stop,off,id,key));
  tickControl();
  return id;
}
JsonDocument result(uint32_t id) {
  auto &r=commandResults[id%RESULT_SLOTS];
  assert(r.id==id);
  JsonDocument d; commandResponse(r,d);
  return d;
}
void check(uint32_t id,const char* error=nullptr) {
  auto d=result(id);
  if (error?(d["state"]!="failed" || d["error"]!=error):d["state"]!="completed") {
    string actual; serializeJson(d,actual);
    cerr<<"command "<<id<<" expected "<<(error?error:"completed")<<", got "<<actual<<endl;
    abort();
  }
}
void expect(const char* path,const char* body="{}",const char* error=nullptr) {
  const auto id=submit(path,body);
  if (writingConfig) { persistConfig(); tickControl(); }
  check(id,error);
}
JsonDocument state() {
  JsonDocument d; assert(!deserializeJson(d,snapshot.c_str())); return d;
}
void origin() { expect(ORIGIN); advance(20); }
void startDemo() {
  readings[0]={true,false,25,65,nowMs};
  readings[1]={true,false,29,30,nowMs};
  origin();
  // Begin in the desert. Only the rain sensor should trigger a watering run.
  const auto move=submit(MOVE,R"({"x":550,"y":175})");
  advance(11000);
  check(move);
  expect(CLIMATE_PATH,R"({"auto_rh":true,"rain_auto_rh":true,"rain_rh":65,"hyst":3})");
  assert(state()["climate"]["spray_state"]=="satisfied" && !pumpStarts);
}
void demo() {
  startDemo();
  expect(CLIMATE_PATH,R"({"rain_rh":68})"); // equality is not below the threshold
  advance(500);
  assert(!moving() && !pumpStarts);
  const auto start=millis();
  expect(CLIMATE_PATH,RAISE);
  string previous;
  uint32_t settled=0,started=0,stopped=0;
  for(int i=0;i<1400;++i) {
    auto d=state();
    string stage=d["climate"]["spray_state"].as<const char *>();
    if (stage!=previous) {
      cout<<millis()-start<<" ms  "<<stage<<"  XY=("<<pos(0)<<", "<<pos(1)<<")  pump="<<pump<<"%"<<endl;
      previous=stage;
    }
    if (pumping) assert(!moving() && reachedGoal() && pos(0)==150 && pos(1)==175 && owner==AUTO_SPRAY);
    if (owner==AUTO_SPRAY && sprayStage==SPRAY_SETTLE && !settled) settled=millis();
    if (pumping && !started) started=millis();
    if (started && !pumping && !stopped) stopped=millis();
    advance(10);
  }
  assert(settled && started-settled==500 && stopped-started==3000);
  assert(pumpStarts==1 && sprayUsed==1 && owner==IDLE && !standby && !pumping);
  assert(state()["climate"]["spray_state"]=="cooldown");
  advance(30000); assert(!moving() && pumpStarts==1);
  readings[0].rh=75; advance(100000);
  assert(state()["climate"]["spray_state"]=="satisfied" && pumpStarts==1);
}
void scenario(const string &name) {
  if (name=="rain") demo();
  else if (name=="motion") {
    constexpr auto go=R"({"x":1,"y":0})";
    expect(MOVE,go,"motor_disabled");
    expect(ENABLE,R"({"enabled":true})"); advance(20); expect(MOVE,go,"not_homed");
    expect(ENABLE,R"({"enabled":false})"); expect(ORIGIN); expect(MOVE,go,"enable_settling"); advance(10);
    expect(MOVE,R"({"x":-1,"y":0,"relative":true})","soft_limit_min");
    expect(TEST,R"({"device":"y","negative":true})","soft_limit_min");
    expect(MOVE,R"({"x":701,"y":0})","soft_limit_max");
    expect(MOVE,R"({"x":0,"y":351})","soft_limit_max");
    auto d=state();
    assert(!moving() && d["last_error"]=="soft_limit_max");
    auto id=submit(MOVE,R"({"x":700,"y":350})");
    assert(result(id)["state"]=="running" && state()["motion"]["command_id"]==id);
    expect(MOVE,go,"motion_busy");
    advance(500);
    assert(state()["motion"]["progress_pct"].as<float>()>0);
    finishMove(); check(id);
    assert(!state()["motion"]["moving"].as<bool>() && pos(0)==700 && pos(1)==350);
  } else if (name=="travel") {
    origin(); axis[0]->setCurrentPosition(500*80); axis[1]->setCurrentPosition(160*80);
    expect(CAL,R"({"set_max":"x"})","desert_spray_point_out_of_bounds");
    expect(CAL,R"({"set_max":"y"})","rain_spray_point_out_of_bounds");
    axis[0]->setCurrentPosition(600*80);
    expect(CAL,R"({"set_max":"x"})"); assert(cfg.max[0]==600);
    expect(MOVE,R"({"x":601,"y":160})","soft_limit_max");
    constexpr auto edit=R"({"x_max":700,"confirmed":true})";
    expect(CAL,edit,"release_before_travel_edit");
    expect(ENABLE,R"({"enabled":false})");
    expect(CAL,R"({"x_max":700})","invalid_parameters");
    expect(CAL,edit); assert(cfg.max[0]==700 && !homed);
    origin(); auto id=submit(MOVE,R"({"x":601,"y":160})"); finishMove(); check(id);
  } else if (name=="calibration" || name=="patrol") {
    origin(); advance(11000); readings[0]={true,false,25,40,nowMs};
    expect(SESSION,BEGIN);
    if (name=="calibration") expect(CLIMATE_PATH,R"({"auto_rh":true})");
    else {
      expect("/api/timelapse/config",R"({"active":true,"mode":"patrol"})");
      CamResult ok{stationaryJob,200}; xQueueSend(camResults,&ok,0);
    }
    advance(59999);
    assert(owner==CALIBRATION && !moving() && !pumping && !pumpStarts);
    advance(1);
    assert(!calibrationActive && moving() && owner==(name=="patrol"?TIMELAPSE_PATROL:AUTO_SPRAY));
  } else if (name=="exhausted") {
    origin(); expect(SESSION,BEGIN);
    for(int i=0;i<5;++i) {
      auto id=submit(STEP_PATH,R"({"axis":"x","steps":1000})");
      advance(3000); check(id);
    }
    auto d=state();
    assert(d["motion"]["calibration_active"]==true && d["motion"]["calibration_remaining"]==0);
    expect(STEP_PATH,R"({"axis":"x","steps":1})","calibration_budget_exceeded");
    expect(SESSION,R"({"active":false})"); assert(!calibrationActive); expect(ORIGIN);
  } else if (name=="batch") {
    autoTemp=true;
    expect(ACT,R"({"lamp_rain":50,"fan":80,"pump_pct":60,"pump_sec":3,"servo_deg":45})","heater_lockout");
    assert(!fan && !pump && !servo && autoTemp && !pumpStarts);
    auto id=submit(ACT,R"({"pump_pct":40,"pump_sec":2})");
    expect(ACT,R"({"pump_pct":50,"fan":70})","pump_active"); assert(!fan);
    expect(ACT,R"({"pump_pct":0})"); check(id,"cancelled_by_pump_stop");
    assert(!pumping && !pump);
  } else if (name=="climate") {
    advance(9999); assert(!humidityBudgetReady); advance(1); assert(humidityBudgetReady);
    readings[0]={true,false,23,40,nowMs};
    expect(ACT,R"({"lamp_rain":30})");
    advance(4999,false); assert(lamp[0]==30); advance(1,false); assert(!lamp[0]);
  } else if (name=="disabled") {
    startDemo();
    expect(CLIMATE_PATH,R"({"rain_rh":80,"pump_max_pct":0,"spray_points":[{"x":50,"y":30},{"x":70,"y":30}]})");
    advance(20000);
    assert(!moving() && !pumpStarts && pos(0)==550 && state()["climate"]["spray_state"]=="pump_disabled");
  } else if (name=="recheck") {
    startDemo(); expect(CLIMATE_PATH,RAISE); assert(moving()); finishMove();
    advance(400); readings[0].rh=74; advance(500);
    assert(owner==IDLE && !pumpStarts);
    readings[0].rh=60; advance(1000); assert(pumping);
    readings[0].ok=false; advance(20);
    assert(!pumping && !standby && owner==IDLE && pumpStarts==1);
  } else if (name=="quota") {
    startDemo();
    expect(CLIMATE_PATH,R"({"rain_rh":80,"cooldown_s":1,"pulse_sec":1,"per_hour":1})");
    advance(13000);
    assert(state()["climate"]["spray_state"]=="quota" && !moving() && pumpStarts==1);
  } else if (name=="retarget") {
    startDemo(); expect(CLIMATE_PATH,RAISE); advance(1000);
    expect(CLIMATE_PATH,R"({"rain_rh":60})"); advance(12000);
    assert(!pumpStarts && !moving() && owner==IDLE);
    expect(CLIMATE_PATH,RAISE); advance(700); assert(pumping);
    writeOk=false;
    expect(CLIMATE_PATH,R"({"auto_rh":false})");
    assert(!autoRh && !pumping && !standby && pumpStarts==1);
  } else if (name=="timed") {
    auto id=submit("/api/feeder/dispense","{}","feed");
    assert(result(id)["state"]=="running" && dispensing);
    advance(499); assert(dispensing);
    advance(1); check(id); assert(!dispensing && servo==cfg.servoClose);
    assert(submit("/api/feeder/dispense","{}","feed")==id && !dispensing);
    id=submit(ACT,R"({"pump_pct":40,"pump_sec":2})");
    assert(result(id)["state"]=="running" && pumpStarts==1);
    advance(2000); check(id); assert(!pumping);
    auto waiting=submit(ACT,R"({"pump_pct":40,"pump_sec":2})");
    expect(ACT,R"({"pump_pct":0})"); check(waiting,"cancelled_by_pump_stop");
    advance(5000); assert(!pump && pumpStarts==1);
  } else if (name=="failure") {
    startDemo(); expect(CLIMATE_PATH,RAISE); finishMove(); advance(100);
    // Simulate an output becoming unavailable after the trip was scheduled.
    standby=true; standbyAt=nowMs+2000; advance(1000);
    assert(state()["climate"]["spray_state"]=="pump_start_failed" && !pumpStarts);
    advance(5000); assert(!pumpStarts && !moving());
  } else if (name=="stop_pump") {
    startDemo(); expect(CLIMATE_PATH,RAISE); finishMove(); advance(600); assert(pumping);
    expect("/api/estop",R"({"active":true})"); advance(120000);
    assert(owner==ESTOP && !pumping && !standby && !enabled && pumpStarts==1);
  } else if (name=="status") {
    expect(CAL,R"({"limits_enabled":true,"max_speed_mm_s":45,"accel_mm_s2":110})");
    expect(CLIMATE_PATH,R"({"manual_pump_sec":6})");
    auto d=state(); auto m=d["motion"];
    assert(m["limits_enabled"]==true && m["max_speed_mm_s"]==45 && m["accel_mm_s2"]==110);
    assert(m["ena_active_low"]==false && d["actuators"]["manual_pump_sec"]==6 && d["config_revision"]==2);
    origin(); lowPin=LIMIT[0]; advance(10);
    assert(owner==ESTOP && !homed && !enabled);
  } else if (name=="persistence") {
    writeOk=false;
    const auto id=submit(CLIMATE_PATH,R"({"auto_rh":true,"rain_rh":77})");
    assert(!autoRh && cfg.targetRh[0]==70 && state()["config_pending"]==true);
    advance(10); check(id,"nvs_write_failed");
    assert(!autoRh && cfg.targetRh[0]==70 && !configRevision);
    writeOk=true;
    const auto interrupted=submit(CLIMATE_PATH,R"({"auto_rh":true,"rain_rh":74})");
    requestEmergency(); advance(10); check(interrupted,"config_saved_during_estop");
    assert(owner==ESTOP && !autoRh && !enabled && !pumping);
  } else if (name=="types") {
    origin(); axis[0]->setCurrentPosition(100*80); axis[1]->setCurrentPosition(30*80);
    expect(MOVE,R"({"x":1,"y":0,"relative":"true"})","invalid_parameters");
    expect(TEST,R"({"device":"y","negative":"true"})","invalid_parameters");
    assert(!moving() && pos(0)==100 && pos(1)==30);
  } else if (name=="photo") {
    camStatus["sd_ok"]=true;
    auto id=submit(TEST,R"({"device":"camera"})"); assert(result(id)["state"]=="running");
    CamResult failure{testJob,503}; xQueueSend(camResults,&failure,0); tickControl();
    check(id,"camera_capture_failed");
    id=submit(TEST,R"({"device":"camera"})");
    CamResult ok{testJob,200}; xQueueSend(camResults,&ok,0); tickControl(); check(id);
  } else if (name=="retry") {
    origin();
    constexpr auto req=R"({"x":1,"y":0,"relative":true})";
    const auto id=submit(MOVE,req,"retry");
    assert(submit(MOVE,req,"retry")==id && moving());
    finishMove(); check(id);
    assert(submit(MOVE,req,"retry")==id && pos(0)==1 && !moving());
    uint32_t second=0; bool conflict=false;
    assert(!enqueue(MOVE,"{}",false,false,second,"retry",&conflict) && conflict);
    assert(submit(MOVE,req,"another")!=id); finishMove(); assert(pos(0)==2);
  } else if (name=="stop") {
    startDemo(); expect(CLIMATE_PATH,RAISE); advance(1000); assert(moving());
    expect("/api/estop",R"({"active":true})");
    advance(11000); assert(!enabled && !moving() && !homed && !autoRh && !pumpStarts);
  } else if (name=="interruption") {
    origin();
    auto id=submit(MOVE,R"({"x":70,"y":0})"); advance(100);
    expect("/api/estop",R"({"active":true})"); check(id,"cancelled_by_estop");
    assert(!moving() && !homed && owner==ESTOP);
  } else abort();
}

#include "session.h"

int main(int argc,char **argv) {
  assert(argc==2); boot();
  if (string(argv[1])=="--interactive") { interactive(); return 0; }
  scenario(argv[1]); cout<<"PASS "<<argv[1]<<endl;
}
